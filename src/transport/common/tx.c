//
// Copyright (c) 2022 ZettaScale Technology
//
// This program and the accompanying materials are made available under the
// terms of the Eclipse Public License 2.0 which is available at
// http://www.eclipse.org/legal/epl-2.0, or the Apache License, Version 2.0
// which is available at https://www.apache.org/licenses/LICENSE-2.0.
//
// SPDX-License-Identifier: EPL-2.0 OR Apache-2.0
//
// Contributors:
//   ZettaScale Zenoh Team, <zenoh@zettascale.tech>
//

#include "zenoh-pico/transport/common/tx.h"

#include "zenoh-pico/api/constants.h"
#include "zenoh-pico/protocol/codec/core.h"
#include "zenoh-pico/protocol/codec/network.h"
#include "zenoh-pico/protocol/codec/transport.h"
#include "zenoh-pico/protocol/definitions/transport.h"
#include "zenoh-pico/session/utils.h"
#include "zenoh-pico/transport/raweth/tx.h"
#include "zenoh-pico/transport/transport.h"
#include "zenoh-pico/transport/utils.h"
#include "zenoh-pico/utils/endianness.h"
#include "zenoh-pico/utils/logging.h"

#if defined(Z_TEST_HOOKS)
#include "zenoh-pico/session/loopback.h"

static _z_session_send_override_fn _z_send_n_msg_override = NULL;

void _z_transport_set_send_n_msg_override(_z_session_send_override_fn fn) { _z_send_n_msg_override = fn; }
#endif

/*------------------ Transmission helper ------------------*/

static inline bool _z_transport_tx_get_express_status(const _z_network_message_t *msg) {
    switch (msg->_tag) {
        case _Z_N_DECLARE:
            // phase-290 / nano-ros #213 — declarations ALWAYS bypass the tx
            // batch. Declares (subscriber/queryable/liveliness tokens) are
            // rare, tiny control-plane messages; batching them buys no
            // throughput but delays them past app-level readiness signals:
            // an action server's "ready" banner printed after z_declare_*
            // returns outran its still-batched queryable declaration by a
            // flush period, so a client's immediately-fired (express) goal
            // query found "no matching queryables" at the router and the
            // exchange hung. Same treatment as requests/replies below.
            return true;
        case _Z_N_PUSH:
            return _Z_HAS_FLAG(msg->_body._push._qos._val, _Z_N_QOS_IS_EXPRESS_FLAG);
        case _Z_N_REQUEST:
            return _Z_HAS_FLAG(msg->_body._request._ext_qos._val, _Z_N_QOS_IS_EXPRESS_FLAG);
        case _Z_N_RESPONSE:
            return _Z_HAS_FLAG(msg->_body._response._ext_qos._val, _Z_N_QOS_IS_EXPRESS_FLAG);
        default:
            return false;
    }
}
static _z_zint_t _z_transport_tx_get_sn(_z_transport_common_t *ztc, z_reliability_t reliability) {
    _z_zint_t sn;
    if (reliability == Z_RELIABILITY_RELIABLE) {
        sn = ztc->_sn_tx_reliable;
        ztc->_sn_tx_reliable = _z_sn_increment(ztc->_sn_res, ztc->_sn_tx_reliable);
    } else {
        sn = ztc->_sn_tx_best_effort;
        ztc->_sn_tx_best_effort = _z_sn_increment(ztc->_sn_res, ztc->_sn_tx_best_effort);
    }
    return sn;
}

// nano-ros issue 2614 -- how a send under split lock talks back to
// `_z_transport_tx_send_n_msg`, which took `_mutex_tx` for it. A send that
// would otherwise wait for a busy link, or write it, while holding
// `_mutex_tx` releases `_mutex_tx` instead (`released`) when it may
// (`can_release`: not under BATCH_TX_MUTEX, which keeps the mutex across
// sends). With `retry` it has changed nothing that matters and asks to be
// run again from the start once the link is free.
typedef struct {
    bool can_release;
    bool released;
    bool retry;
} _z_transport_tx_ctl_t;

#if Z_FEATURE_TX_SPLIT_LOCK == 1 && Z_FEATURE_MULTI_THREAD == 1
static inline bool _z_transport_tx_ctl_may_release(const _z_transport_tx_ctl_t *ctl) {
    return (ctl != NULL) && ctl->can_release && !ctl->released;
}

static inline void _z_transport_tx_ctl_release(_z_transport_common_t *ztc, _z_transport_tx_ctl_t *ctl) {
    _z_transport_tx_mutex_unlock(ztc);
    ctl->released = true;
}

// Release `_mutex_tx` and ask for the send to start over once the link,
// which another writer holds, is free.
static inline z_result_t _z_transport_tx_ctl_retry(_z_transport_common_t *ztc, _z_transport_tx_ctl_t *ctl) {
    _z_transport_tx_ctl_release(ztc, ctl);
    ctl->retry = true;
    return _Z_RES_OK;
}

// The SN the next send on this channel takes, and putting one back. Caller
// holds `_mutex_tx`.
static inline _z_zint_t _z_transport_tx_sn_after(const _z_transport_common_t *ztc, z_reliability_t reliability) {
    return (reliability == Z_RELIABILITY_RELIABLE) ? ztc->_sn_tx_reliable : ztc->_sn_tx_best_effort;
}

static inline void _z_transport_tx_sn_set(_z_transport_common_t *ztc, z_reliability_t reliability, _z_zint_t sn) {
    if (reliability == Z_RELIABILITY_RELIABLE) {
        ztc->_sn_tx_reliable = sn;
    } else {
        ztc->_sn_tx_best_effort = sn;
    }
}
#endif

#if Z_FEATURE_FRAGMENTATION == 1
static z_result_t _z_transport_tx_drain_pending_spare_locked(_z_transport_common_t *ztc,
                                                             _z_transport_peer_unicast_slist_t *peers);
#if Z_FEATURE_TX_SPLIT_LOCK == 1
static z_result_t _z_transport_tx_send_finalized_locked(_z_transport_common_t *ztc, const _z_wbuf_t *wbuf,
                                                        _z_transport_peer_unicast_slist_t *peers);
#endif

#if Z_FEATURE_TX_SPLIT_LOCK == 0
static z_result_t _z_transport_tx_send_fragment_inner(_z_transport_common_t *ztc, _z_wbuf_t *frag_buff,
                                                      const _z_network_message_t *n_msg, z_reliability_t reliability,
                                                      _z_zint_t first_sn, _z_transport_peer_unicast_slist_t *peers) {
    bool is_first = true;
    _z_zint_t sn = first_sn;
    // Encode message on temp buffer
    _Z_RETURN_IF_ERR(_z_network_message_encode(frag_buff, n_msg));
    // Fragment message
    while (_z_wbuf_len(frag_buff) > 0) {
        // Get fragment sequence number
        if (!is_first) {
            sn = _z_transport_tx_get_sn(ztc, reliability);
        }
        // Serialize fragment
        __unsafe_z_prepare_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
        z_result_t ret = __unsafe_z_serialize_zenoh_fragment(&ztc->_wbuf, frag_buff, reliability, sn, is_first);
        if (ret != _Z_RES_OK) {
            _Z_ERROR("Fragment serialization failed with err %d", ret);
            return ret;
        }
        // Send fragment
        __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
        if (peers == NULL) {
            _Z_RETURN_IF_ERR(_z_link_send_wbuf(ztc->_link, &ztc->_wbuf, NULL));
        } else {
            _z_transport_peer_unicast_slist_t *curr_list = peers;
            while (curr_list != NULL) {
                _z_transport_peer_unicast_t *curr_peer = _z_transport_peer_unicast_slist_value(curr_list);
                // Send on peer socket
                _z_link_send_wbuf(ztc->_link, &ztc->_wbuf, &curr_peer->_socket);
                curr_list = _z_transport_peer_unicast_slist_next(curr_list);
            }
        }
        ztc->_transmitted = true;  // Tell session we transmitted data
        is_first = false;
    }
    return _Z_RES_OK;
}
#endif

#if Z_FEATURE_TX_SPLIT_LOCK == 1
// nano-ros issue 2614 -- how many fragments `__unsafe_z_serialize_zenoh_fragment`
// cuts `len` encoded bytes into, each in a buffer of `ztc->_wbuf_spare`'s
// capacity. It mirrors that function: a fragment header is the header byte,
// the SN as a z-int and, on the first fragment only, the one-byte FIRST
// extension (no DROP extension is ever sent); the final flag does not change
// the size. 0 when a buffer cannot hold a header.
static size_t _z_transport_tx_fragment_count(const _z_transport_common_t *ztc, size_t len, _z_zint_t first_sn) {
    size_t room = _z_wbuf_capacity(&ztc->_wbuf_spare);
    if (ztc->_link->_cap._flow == Z_LINK_CAP_FLOW_STREAM) {
        if (room <= _Z_MSG_LEN_ENC_SIZE) {
            return 0;
        }
        room -= _Z_MSG_LEN_ENC_SIZE;
    }
    size_t count = 0;
    _z_zint_t sn = first_sn;
    bool first = true;
    while (len > 0) {
        size_t hdr = 1u + (size_t)_z_zint_len((uint64_t)sn) + (first ? 1u : 0u);
        if (room <= hdr) {
            return 0;
        }
        size_t take = (len < room - hdr) ? len : room - hdr;
        len -= take;
        count++;
        first = false;
        sn = _z_sn_increment(ztc->_sn_res, sn);
    }
    return count;
}

// Write the fragments of `frag_buff` with the SNs first_sn, first_sn + 1, ...
// (count of them, reserved by the caller). Caller holds `_mutex_link_tx` and
// NOT necessarily `_mutex_tx`: the fragments are serialized into the spare,
// which only a link-mutex holder touches (the caller drained it first), never
// into `_wbuf`, which publishers keep appending to.
static z_result_t _z_transport_tx_write_fragments_locked(_z_transport_common_t *ztc, _z_wbuf_t *frag_buff,
                                                         z_reliability_t reliability, _z_zint_t first_sn, size_t count,
                                                         _z_transport_peer_unicast_slist_t *peers) {
    _z_wbuf_t *wbuf = &ztc->_wbuf_spare;
    _z_zint_t sn = first_sn;
    bool is_first = true;
    size_t written = 0;
    z_result_t ret = _Z_RES_OK;
    while ((ret == _Z_RES_OK) && (_z_wbuf_len(frag_buff) > 0)) {
        if (written == count) {
            // Unreachable while _z_transport_tx_fragment_count mirrors the
            // serializer; a further fragment would reuse a SN another
            // sender already holds.
            _Z_ERROR("Fragment train outgrew its %u reserved sequence numbers", (unsigned)count);
            ret = _Z_ERR_TRANSPORT_TX_FAILED;
            break;
        }
        __unsafe_z_prepare_wbuf(wbuf, ztc->_link->_cap._flow);
        ret = __unsafe_z_serialize_zenoh_fragment(wbuf, frag_buff, reliability, sn, is_first);
        if (ret != _Z_RES_OK) {
            _Z_ERROR("Fragment serialization failed with err %d", ret);
            break;
        }
        __unsafe_z_finalize_wbuf(wbuf, ztc->_link->_cap._flow);
        ret = _z_transport_tx_send_finalized_locked(ztc, wbuf, peers);
        sn = _z_sn_increment(ztc->_sn_res, sn);
        is_first = false;
        written++;
    }
    _z_wbuf_reset(wbuf);
    return ret;
}
#endif

// `ctl` may be NULL (the mutex is then never released here).
static z_result_t _z_transport_tx_send_fragment(_z_transport_common_t *ztc, const _z_network_message_t *n_msg,
                                                z_reliability_t reliability, _z_zint_t first_sn,
                                                _z_transport_peer_unicast_slist_t *peers, _z_transport_tx_ctl_t *ctl) {
    // Create an expandable wbuf for fragmentation
    _z_wbuf_t frag_buff = _z_wbuf_make(_Z_FRAG_BUFF_BASE_SIZE, true);
#if Z_FEATURE_TX_SPLIT_LOCK == 1
    // nano-ros issue 2575 — under split lock every link write holds the link
    // mutex, the fragments included. A batch the overflow path just parked in
    // the spare carries OLDER sequence numbers than these fragments (it is the
    // batch this message overflowed), so it ships first, under the same hold:
    // the fragments used to go out ahead of it, and a reliable receiver saw
    // its sequence numbers out of order.
    //
    // nano-ros issue 2614 -- the fragments no longer go out under `_mutex_tx`,
    // which made every publisher wait out the whole train. Under `_mutex_tx`
    // this call encodes the message, reserves one SN per fragment (so nothing
    // encoded later can take one of them) and takes the link mutex (so nothing
    // written later can reach the wire first); then it releases `_mutex_tx` and
    // writes the parked batch and the fragments under the link mutex alone, in
    // the spare. The wire keeps SN order and a train stays unbroken, which a
    // receiver's defragmentation needs. When another writer holds the link,
    // this call does not wait for it holding `_mutex_tx`: it gives `first_sn`
    // back (it is the last SN taken) and asks to be run again.
    z_result_t ret = _z_network_message_encode(&frag_buff, n_msg);
    size_t count = 0;
    if (ret == _Z_RES_OK) {
        count = _z_transport_tx_fragment_count(ztc, _z_wbuf_len(&frag_buff), first_sn);
        if (count == 0) {
            _Z_ERROR("A batch of %u bytes cannot hold a fragment", (unsigned)_z_wbuf_capacity(&ztc->_wbuf_spare));
            ret = _Z_ERR_TRANSPORT_TX_FAILED;
        }
    }
    bool locked = false;
#if Z_FEATURE_MULTI_THREAD == 1
    if ((ret == _Z_RES_OK) && _z_transport_tx_ctl_may_release(ctl) &&
        (_z_transport_tx_sn_after(ztc, reliability) == _z_sn_increment(ztc->_sn_res, first_sn))) {
        if (_z_transport_link_tx_try_lock(ztc) != _Z_RES_OK) {
            _z_transport_tx_sn_set(ztc, reliability, first_sn);
            _z_wbuf_clear(&frag_buff);
            return _z_transport_tx_ctl_retry(ztc, ctl);
        }
        locked = true;
    }
#endif
    if (ret == _Z_RES_OK) {
        for (size_t i = 1; i < count; i++) {
            (void)_z_transport_tx_get_sn(ztc, reliability);
        }
        if (!locked) {
            _z_transport_link_tx_lock(ztc);
        }
#if Z_FEATURE_MULTI_THREAD == 1
        if (_z_transport_tx_ctl_may_release(ctl)) {
            _z_transport_tx_ctl_release(ztc, ctl);
        }
#endif
        ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
        if (ret == _Z_RES_OK) {
            ret = _z_transport_tx_write_fragments_locked(ztc, &frag_buff, reliability, first_sn, count, peers);
        }
        _z_transport_link_tx_unlock(ztc);
    }
#else
    _ZP_UNUSED(ctl);
    // Send message as fragments
    z_result_t ret = _z_transport_tx_send_fragment_inner(ztc, &frag_buff, n_msg, reliability, first_sn, peers);
#endif
    // Clear the buffer as it's no longer required
    _z_wbuf_clear(&frag_buff);
    return ret;
}

#else
static z_result_t _z_transport_tx_send_fragment(_z_transport_common_t *ztc, const _z_network_message_t *n_msg,
                                                z_reliability_t reliability, _z_zint_t first_sn,
                                                _z_transport_peer_unicast_slist_t *peers, _z_transport_tx_ctl_t *ctl) {
    _ZP_UNUSED(ctl);
    _ZP_UNUSED(ztc);
    _ZP_UNUSED(n_msg);
    _ZP_UNUSED(reliability);
    _ZP_UNUSED(first_sn);
    _ZP_UNUSED(peers);
    _Z_INFO("Sending the message required fragmentation feature that is deactivated.");
    return _Z_RES_OK;
}
#endif

static inline bool _z_transport_tx_batch_has_data(_z_transport_common_t *ztc) {
#if Z_FEATURE_BATCHING == 1
    return (ztc->_batch_state == _Z_BATCHING_ACTIVE) && (ztc->_batch_count > 0);
#else
    _ZP_UNUSED(ztc);
    return false;
#endif
}

// phase-282 (#145) — the raw wire write for an already-FINALIZED buffer.
// Caller MUST hold `_mutex_link_tx` (lock order: tx -> link).
static z_result_t _z_transport_tx_send_finalized_locked(_z_transport_common_t *ztc, const _z_wbuf_t *wbuf,
                                                        _z_transport_peer_unicast_slist_t *peers) {
    z_result_t ret = _Z_RES_OK;
    if (peers == NULL) {
        ret = _z_link_send_wbuf(ztc->_link, wbuf, NULL);
    } else {
        _z_transport_peer_unicast_slist_t *curr_list = peers;
        while (curr_list != NULL) {
            _z_transport_peer_unicast_t *curr_peer = _z_transport_peer_unicast_slist_value(curr_list);
            // Send on peer socket
            _z_link_send_wbuf(ztc->_link, wbuf, &curr_peer->_socket);
            curr_list = _z_transport_peer_unicast_slist_next(curr_list);
        }
    }
    if (ret == _Z_RES_OK) {
        ztc->_transmitted = true;  // Tell session we transmitted data
    }
    return ret;
}

// phase-282 W2.c (#145) — ship a batch parked by the overflow steal. Caller
// must hold `_mutex_tx` AND `_mutex_link_tx`: the spare buffer is read by
// sends under the LINK mutex and swapped by steals under BOTH, so every spare
// access requires the link mutex (this closes the race where a concurrent
// overflow swapped into the spare while a detached send was reading it).
static z_result_t _z_transport_tx_drain_pending_spare_locked(_z_transport_common_t *ztc,
                                                             _z_transport_peer_unicast_slist_t *peers) {
#if Z_FEATURE_TX_SPLIT_LOCK == 1
    if (ztc->_spare_pending) {
        z_result_t ret = _z_transport_tx_send_finalized_locked(ztc, &ztc->_wbuf_spare, peers);
        _z_wbuf_reset(&ztc->_wbuf_spare);
        ztc->_spare_pending = false;
        return ret;
    }
#else
    _ZP_UNUSED(ztc);
    _ZP_UNUSED(peers);
#endif
    return _Z_RES_OK;
}

static z_result_t _z_transport_tx_flush_buffer(_z_transport_common_t *ztc, _z_transport_peer_unicast_slist_t *peers) {
    __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
    _z_transport_link_tx_lock(ztc);
    // Ship any overflow-parked batch first (older SNs), then this buffer —
    // one link-mutex hold covers both, so nothing interleaves between them.
    z_result_t ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
    if (ret == _Z_RES_OK) {
        ret = _z_transport_tx_send_finalized_locked(ztc, &ztc->_wbuf, peers);
    }
    _z_transport_link_tx_unlock(ztc);
    _Z_RETURN_IF_ERR(ret);
#if Z_FEATURE_BATCHING == 1
    ztc->_batch_count = 0;
#endif
    return _Z_RES_OK;
}

// nano-ros issue 2614 -- an express message was just encoded into `_wbuf`
// (behind `had_data` batched ones, or alone in a fresh frame that took `sn`),
// and goes out now. Under split lock the write leaves `_mutex_tx` the way the
// batch flush does: take the link mutex, steal `_wbuf` into the spare, release
// `_mutex_tx`, write. When the link is busy, or a parked batch must go first,
// the encode is undone and the send asked to start over (the parked batch is
// shipped first, under the link mutex alone), so no publisher waits behind
// this one for the link.
static z_result_t _z_transport_tx_flush_express(_z_transport_common_t *ztc, _z_transport_peer_unicast_slist_t *peers,
                                                _z_transport_tx_ctl_t *ctl, z_reliability_t reliability, bool had_data,
                                                size_t prev_wpos, _z_zint_t sn) {
#if Z_FEATURE_TX_SPLIT_LOCK == 1 && Z_FEATURE_BATCHING == 1 && Z_FEATURE_MULTI_THREAD == 1
    // Undoing the encode needs either the earlier batch (cut back to it) or
    // the SN the fresh frame took to still be the last one taken.
    bool undoable = had_data || (_z_transport_tx_sn_after(ztc, reliability) == _z_sn_increment(ztc->_sn_res, sn));
    if (_z_transport_tx_ctl_may_release(ctl) && undoable) {
        bool locked = _z_transport_link_tx_try_lock(ztc) == _Z_RES_OK;
        if (!locked || ztc->_spare_pending) {
            if (had_data) {
                _z_wbuf_set_wpos(&ztc->_wbuf, prev_wpos);
            } else {
                _z_transport_tx_sn_set(ztc, reliability, sn);
            }
            if (!locked) {
                return _z_transport_tx_ctl_retry(ztc, ctl);
            }
            _z_transport_tx_ctl_release(ztc, ctl);
            z_result_t drain_ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
            _z_transport_link_tx_unlock(ztc);
            ctl->retry = (drain_ret == _Z_RES_OK);
            return drain_ret;
        }
        __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
        _z_wbuf_t stolen = ztc->_wbuf;
        ztc->_wbuf = ztc->_wbuf_spare;
        ztc->_wbuf_spare = stolen;
        ztc->_batch_count = 0;
        _z_transport_tx_ctl_release(ztc, ctl);
        z_result_t ret = _z_transport_tx_send_finalized_locked(ztc, &ztc->_wbuf_spare, peers);
        _z_wbuf_reset(&ztc->_wbuf_spare);
        _z_transport_link_tx_unlock(ztc);
        return ret;
    }
#else
    _ZP_UNUSED(ctl);
    _ZP_UNUSED(reliability);
    _ZP_UNUSED(had_data);
    _ZP_UNUSED(prev_wpos);
    _ZP_UNUSED(sn);
#endif
    return _z_transport_tx_flush_buffer(ztc, peers);
}

static z_result_t _z_transport_tx_flush_or_incr_batch(_z_transport_common_t *ztc,
                                                      _z_transport_peer_unicast_slist_t *peers) {
#if Z_FEATURE_BATCHING == 1
    if (ztc->_batch_state == _Z_BATCHING_ACTIVE) {
        // Increment batch count
        ztc->_batch_count++;
        return _Z_RES_OK;
    } else {
        return _z_transport_tx_flush_buffer(ztc, peers);
    }
#else
    return _z_transport_tx_flush_buffer(ztc, peers);
#endif
}

static z_result_t _z_transport_tx_batch_overflow(_z_transport_common_t *ztc, const _z_network_message_t *n_msg,
                                                 z_reliability_t reliability, _z_zint_t sn, size_t prev_wpos,
                                                 _z_transport_peer_unicast_slist_t *peers, _z_transport_tx_ctl_t *ctl) {
#if Z_FEATURE_BATCHING == 1
    // Remove partially encoded data
    _z_wbuf_set_wpos(&ztc->_wbuf, prev_wpos);
#if Z_FEATURE_TX_SPLIT_LOCK == 1
    // phase-282 W2.c (#145) — steal, don't send: park the full batch in the
    // spare and return immediately; the next flush (flush thread / t_msg /
    // express / cadence) ships it. The overflowing PUBLISHER no longer pays
    // the socket wait — measured as the 2.5x streaming cap when the overflow
    // sent inline. If a previous stolen batch is still parked, ship it now
    // (natural backpressure: at most one parked batch). Spare access requires
    // the link mutex: this also WAITS for any detached send that is reading
    // the spare, so the swap can never corrupt an in-flight write.
    //
    // nano-ros issue 2614 -- neither wait happens under `_mutex_tx` when this
    // call may release it: a busy link, or a parked batch still to ship, sends
    // the publisher back to the start (its partial encode is already undone),
    // after shipping that batch under the link mutex alone, so the other
    // publishers keep appending meanwhile.
#if Z_FEATURE_MULTI_THREAD == 1
    if (_z_transport_tx_ctl_may_release(ctl)) {
        if (_z_transport_link_tx_try_lock(ztc) != _Z_RES_OK) {
            return _z_transport_tx_ctl_retry(ztc, ctl);
        }
        if (ztc->_spare_pending) {
            _z_transport_tx_ctl_release(ztc, ctl);
            z_result_t drain_ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
            _z_transport_link_tx_unlock(ztc);
            if (drain_ret != _Z_RES_OK) {
                return drain_ret;
            }
            ctl->retry = true;
            return _Z_RES_OK;
        }
    } else {
        _z_transport_link_tx_lock(ztc);
    }
#else
    _z_transport_link_tx_lock(ztc);
#endif
    __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
    {
        z_result_t drain_ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
        if (drain_ret != _Z_RES_OK) {
            _z_transport_link_tx_unlock(ztc);
            return drain_ret;
        }
        _z_wbuf_t stolen = ztc->_wbuf;
        ztc->_wbuf = ztc->_wbuf_spare;
        ztc->_wbuf_spare = stolen;
        ztc->_spare_pending = true;
        ztc->_batch_count = 0;
    }
    _z_transport_link_tx_unlock(ztc);
#else
    // Send batch
    _Z_RETURN_IF_ERR(_z_transport_tx_flush_buffer(ztc, peers));
#endif
    // Init buffer
    __unsafe_z_prepare_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
    sn = _z_transport_tx_get_sn(ztc, reliability);
    _z_transport_message_t t_msg = _z_t_msg_make_frame_header(sn, reliability);
    _Z_RETURN_IF_ERR(_z_transport_message_encode(&ztc->_wbuf, &t_msg));
    // Retry encode
    z_result_t ret = _z_network_message_encode(&ztc->_wbuf, n_msg);
    if (ret != _Z_RES_OK) {
        // Message still doesn't fit in buffer, send as fragments
        return _z_transport_tx_send_fragment(ztc, n_msg, reliability, sn, peers, ctl);
    } else {
        if (_z_transport_tx_get_express_status(n_msg)) {
            // Send immediately
            return _z_transport_tx_flush_express(ztc, peers, ctl, reliability, false, 0, sn);
        } else {
            // Increment batch
            ztc->_batch_count++;
        }
    }
    return _Z_RES_OK;
#else
    _ZP_UNUSED(ztc);
    _ZP_UNUSED(n_msg);
    _ZP_UNUSED(reliability);
    _ZP_UNUSED(sn);
    _ZP_UNUSED(prev_wpos);
    _ZP_UNUSED(peers);
    _ZP_UNUSED(ctl);
    return _Z_RES_OK;
#endif
}

static inline size_t _z_transport_tx_save_wpos(_z_wbuf_t *wbuf) {
#if Z_FEATURE_BATCHING == 1
    return _z_wbuf_get_wpos(wbuf);
#else
    _ZP_UNUSED(wbuf);
    return 0;
#endif
}

static z_result_t _z_transport_tx_send_n_msg_inner(_z_transport_common_t *ztc, const _z_network_message_t *n_msg,
                                                   z_reliability_t reliability,
                                                   _z_transport_peer_unicast_slist_t *peers,
                                                   _z_transport_tx_ctl_t *ctl) {
    // Init buffer
    _z_zint_t sn = 0;
    bool batch_has_data = _z_transport_tx_batch_has_data(ztc);
    if (!batch_has_data) {
        __unsafe_z_prepare_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
        sn = _z_transport_tx_get_sn(ztc, reliability);
        _z_transport_message_t t_msg = _z_t_msg_make_frame_header(sn, reliability);
        _Z_RETURN_IF_ERR(_z_transport_message_encode(&ztc->_wbuf, &t_msg));
    }
    // Try encoding the network message
    size_t prev_wpos = _z_transport_tx_save_wpos(&ztc->_wbuf);
    z_result_t ret = _z_network_message_encode(&ztc->_wbuf, n_msg);
    if (ret == _Z_RES_OK) {
        if (_z_transport_tx_get_express_status(n_msg)) {
            // Send immediately
            return _z_transport_tx_flush_express(ztc, peers, ctl, reliability, batch_has_data, prev_wpos, sn);
        } else {
            // Flush buffer or increase batch
            return _z_transport_tx_flush_or_incr_batch(ztc, peers);
        }
    } else if (!batch_has_data) {
        // Message doesn't fit in buffer, send as fragments
        return _z_transport_tx_send_fragment(ztc, n_msg, reliability, sn, peers, ctl);
    } else {
        // Buffer is too full for message
        return _z_transport_tx_batch_overflow(ztc, n_msg, reliability, sn, prev_wpos, peers, ctl);
    }
}

static z_result_t _z_transport_tx_send_t_msg_inner(_z_transport_common_t *ztc, const _z_transport_message_t *t_msg,
                                                   _z_transport_peer_unicast_slist_t *peers) {
    // Send batch if needed
    bool batch_has_data = _z_transport_tx_batch_has_data(ztc);
    if (batch_has_data) {
        _Z_RETURN_IF_ERR(_z_transport_tx_flush_buffer(ztc, peers));
    }
    // Encode transport message
    __unsafe_z_prepare_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
    _Z_RETURN_IF_ERR(_z_transport_message_encode(&ztc->_wbuf, t_msg));
    // Send message
    return _z_transport_tx_flush_buffer(ztc, peers);
}

z_result_t _z_transport_tx_send_t_msg(_z_transport_common_t *ztc, const _z_transport_message_t *t_msg,
                                      _z_transport_peer_unicast_slist_t *peers) {
    z_result_t ret = _Z_RES_OK;
    _Z_DEBUG("Send session message");
    // If sending to a peer list, make sure the peer mutex is locked
    _z_transport_tx_mutex_lock(ztc, true);

    ret = _z_transport_tx_send_t_msg_inner(ztc, t_msg, peers);

    _z_transport_tx_mutex_unlock(ztc);
    return ret;
}

z_result_t _z_transport_tx_send_t_msg_wrapper(_z_transport_common_t *ztc, const _z_transport_message_t *t_msg) {
    return _z_transport_tx_send_t_msg(ztc, t_msg, NULL);
}

z_result_t _z_transport_tx_try_send_t_msg(_z_transport_common_t *ztc, const _z_transport_message_t *t_msg,
                                          _z_transport_peer_unicast_slist_t *peers) {
    // Non-blocking variant: skip the send if the TX mutex is busy.
    // Used by the lease task for keep-alive sends to avoid contending
    // with the app task's entity declarations on _mutex_tx.
    if (_z_transport_tx_mutex_lock(ztc, false) != _Z_RES_OK) {
        return _Z_RES_OK;  // TX busy — caller should retry later
    }
#if Z_FEATURE_TX_SPLIT_LOCK == 1 && Z_FEATURE_BATCHING == 1 && Z_FEATURE_MULTI_THREAD == 1
    // nano-ros issue 6679 -- under split lock no write happens under
    // `_mutex_tx`, the keep-alive's included: it used to take the link mutex
    // BLOCKING while holding `_mutex_tx` (in `_z_transport_tx_flush_buffer`),
    // so a keep-alive that met a flush mid-write stalled every publisher for
    // that write and then its own. A keep-alive only has to prove the session
    // alive, and any frame the peer receives does that, so it never waits:
    //   - the link busy: a writer is proving liveness; skip;
    //   - a parked batch, or a batch in progress: ship that (the link mutex
    //     alone), which proves liveness in its place;
    //   - otherwise: encode the keep-alive into the empty buffer and ship it
    //     the way the batch flush does (steal into the spare, release
    //     `_mutex_tx`, write under the link mutex).
    if (!_z_transport_batch_hold_tx_mutex()) {
        if (_z_transport_link_tx_try_lock(ztc) != _Z_RES_OK) {
            _z_transport_tx_mutex_unlock(ztc);
            return _Z_RES_OK;
        }
        z_result_t ret = _Z_RES_OK;
        if (ztc->_spare_pending) {
            _z_transport_tx_mutex_unlock(ztc);
            ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
            _z_transport_link_tx_unlock(ztc);
            return ret;
        }
        if (!_z_transport_tx_batch_has_data(ztc)) {
            __unsafe_z_prepare_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
            ret = _z_transport_message_encode(&ztc->_wbuf, t_msg);
            if (ret != _Z_RES_OK) {
                _z_wbuf_reset(&ztc->_wbuf);
                _z_transport_link_tx_unlock(ztc);
                _z_transport_tx_mutex_unlock(ztc);
                return ret;
            }
        }
        __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
        _z_wbuf_t stolen = ztc->_wbuf;
        ztc->_wbuf = ztc->_wbuf_spare;
        ztc->_wbuf_spare = stolen;
        ztc->_batch_count = 0;
        _z_transport_tx_mutex_unlock(ztc);
        ret = _z_transport_tx_send_finalized_locked(ztc, &ztc->_wbuf_spare, peers);
        _z_wbuf_reset(&ztc->_wbuf_spare);
        _z_transport_link_tx_unlock(ztc);
        return ret;
    }
#endif
    z_result_t ret = _z_transport_tx_send_t_msg_inner(ztc, t_msg, peers);
    _z_transport_tx_mutex_unlock(ztc);
    return ret;
}

static z_result_t _z_transport_tx_send_n_msg(_z_transport_common_t *ztc, const _z_network_message_t *n_msg,
                                             z_reliability_t reliability, z_congestion_control_t cong_ctrl,
                                             _z_transport_peer_unicast_slist_t *peers) {
    z_result_t ret = _Z_RES_OK;
    _Z_DEBUG("Send network message");

    _z_transport_tx_ctl_t ctl;
    do {
        // Acquire the lock and drop the message if needed
        if (!_z_transport_batch_hold_tx_mutex()) {
            ret = _z_transport_tx_mutex_lock(ztc, cong_ctrl == Z_CONGESTION_CONTROL_BLOCK);
        }
        if (ret != _Z_RES_OK) {
            // Only DROP reaches here: BLOCK waits for the lock. Dropping under DROP
            // is the requested behaviour, not a failure, so report success, as
            // zenoh's DROP does. The try-lock's error is the port's own code (-1,
            // _Z_ERR_GENERIC or an errno mapping), so a caller could not tell it
            // from a real send failure anyway (nano-ros issue 2005).
            _Z_INFO("Dropping zenoh message because of congestion control");
            return _Z_RES_OK;
        }
        // Process message. Under split lock a send that would wait for, or
        // write, the link releases `_mutex_tx` itself (nano-ros issue 2614)
        // and says so in `ctl`; with `retry` it starts over once the link is
        // free.
        ctl.can_release = !_z_transport_batch_hold_tx_mutex();
        ctl.released = false;
        ctl.retry = false;
        ret = _z_transport_tx_send_n_msg_inner(ztc, n_msg, reliability, peers, &ctl);
        if (!ctl.released && !_z_transport_batch_hold_tx_mutex()) {
            _z_transport_tx_mutex_unlock(ztc);
        }
        if (ctl.retry) {
            // Wait for the writer holding the link, without `_mutex_tx`.
            _z_transport_link_tx_lock(ztc);
            _z_transport_link_tx_unlock(ztc);
        }
    } while (ctl.retry && (ret == _Z_RES_OK));
    return ret;
}

#if Z_FEATURE_BATCHING == 1 && Z_FEATURE_TX_SPLIT_LOCK == 1
// Take the link mutex: wait for it under BLOCK, only try under DROP. True when held.
static bool _z_transport_tx_link_acquire(_z_transport_common_t *ztc, z_congestion_control_t cong_ctrl) {
    if (cong_ctrl == Z_CONGESTION_CONTROL_BLOCK) {
        _z_transport_link_tx_lock(ztc);
        return true;
    }
    return _z_transport_link_tx_try_lock(ztc) == _Z_RES_OK;
}
#endif

static z_result_t _z_transport_tx_send_n_batch(_z_transport_common_t *ztc, z_congestion_control_t cong_ctrl,
                                               _z_transport_peer_unicast_slist_t *peers) {
#if Z_FEATURE_BATCHING == 1
    z_result_t ret = _Z_RES_OK;
#if Z_FEATURE_TX_SPLIT_LOCK == 1
    // A parked overflow batch must ship even when the current batch is empty.
    // nano-ros issue 2614 -- and it ships under the link mutex alone: taking
    // the link mutex before releasing `_mutex_tx` keeps it ahead of anything
    // encoded later, and the spare is only touched under the link mutex, so
    // publishers need not wait out its write. Under DROP (the periodic flush)
    // a link that is busy is left alone: the writer holding it, or the next
    // flush, ships the batch.
    if (ztc->_batch_count == 0 && ztc->_spare_pending) {
        if (!_z_transport_batch_hold_tx_mutex()) {
            ret = _z_transport_tx_mutex_lock(ztc, cong_ctrl == Z_CONGESTION_CONTROL_BLOCK);
        }
        if (ret != _Z_RES_OK) {
            return ret;
        }
        if (!_z_transport_tx_link_acquire(ztc, cong_ctrl)) {
            if (!_z_transport_batch_hold_tx_mutex()) {
                _z_transport_tx_mutex_unlock(ztc);
            }
            return _Z_RES_OK;
        }
        if (!_z_transport_batch_hold_tx_mutex()) {
            _z_transport_tx_mutex_unlock(ztc);
        }
        ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
        _z_transport_link_tx_unlock(ztc);
        return ret;
    }
#endif
    // Check batch size
    if (ztc->_batch_count > 0) {
        // Acquire the lock and drop the message if needed
        if (!_z_transport_batch_hold_tx_mutex()) {
            ret = _z_transport_tx_mutex_lock(ztc, cong_ctrl == Z_CONGESTION_CONTROL_BLOCK);
        }
        if (ret != _Z_RES_OK) {
            _Z_INFO("Dropping zenoh batch because of congestion control");
            return ret;
        }
        // Send batch
        _Z_DEBUG("Send network batch");
#if Z_FEATURE_TX_SPLIT_LOCK == 1
        // phase-282 (#145) — STEAL the pending batch instead of sending under
        // `_mutex_tx`: finalize + swap the wbuf with the spare, then release
        // `_mutex_tx` so publishers append to the fresh batch while the (slow)
        // socket write happens under `_mutex_link_tx` only. The link mutex is
        // acquired BEFORE `_mutex_tx` is released so wire order == SN/encode
        // order (a newer express/immediate send cannot overtake the batch).
        if (ztc->_batch_count > 0) {
            // Take the LINK mutex before releasing the tx mutex: wire order
            // stays == SN order, and the spare (our send buffer) cannot be
            // touched by a concurrent overflow steal (spare access requires
            // the link mutex). Under DROP a busy link is not waited for while
            // holding `_mutex_tx` (nano-ros issue 2614): every publisher would
            // wait with it. The batch stays for the next flush.
            if (!_z_transport_tx_link_acquire(ztc, cong_ctrl)) {
                if (!_z_transport_batch_hold_tx_mutex()) {
                    _z_transport_tx_mutex_unlock(ztc);
                }
                return _Z_RES_OK;
            }
            // nano-ros issue 6679 -- an overflow-parked batch (older SNs) goes
            // first, and it goes under the link mutex alone: the spare is
            // what this batch would be swapped into, so draining it here
            // would write a whole batch to the socket under `_mutex_tx`,
            // stalling every publisher for it. Release `_mutex_tx` (holding
            // the link keeps the parked batch ahead of anything encoded
            // later), ship the parked batch, and leave the current one for
            // the next flush -- the same shape as the empty-batch branch
            // above and as the express and overflow paths. Cost: after an
            // overflow, the current batch waits up to one more flush period.
            if (ztc->_spare_pending && !_z_transport_batch_hold_tx_mutex()) {
                _z_transport_tx_mutex_unlock(ztc);
                ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
                _z_transport_link_tx_unlock(ztc);
                return ret;
            }
            __unsafe_z_finalize_wbuf(&ztc->_wbuf, ztc->_link->_cap._flow);
            // Ship any overflow-parked batch first (older SNs). Reached only
            // when the batch holds `_mutex_tx` for its whole life, where it
            // cannot be released.
            ret = _z_transport_tx_drain_pending_spare_locked(ztc, peers);
            if (ret != _Z_RES_OK) {
                _z_transport_link_tx_unlock(ztc);
                if (!_z_transport_batch_hold_tx_mutex()) {
                    _z_transport_tx_mutex_unlock(ztc);
                }
                return ret;
            }
            _z_wbuf_t stolen = ztc->_wbuf;
            ztc->_wbuf = ztc->_wbuf_spare;
            ztc->_wbuf_spare = stolen;
            ztc->_batch_count = 0;
            if (!_z_transport_batch_hold_tx_mutex()) {
                _z_transport_tx_mutex_unlock(ztc);
            }
            ret = _z_transport_tx_send_finalized_locked(ztc, &ztc->_wbuf_spare, peers);
            _z_wbuf_reset(&ztc->_wbuf_spare);
            _z_transport_link_tx_unlock(ztc);
            return ret;
        }
        if (!_z_transport_batch_hold_tx_mutex()) {
            _z_transport_tx_mutex_unlock(ztc);
        }
        return _Z_RES_OK;
#else
        ret = _z_transport_tx_flush_buffer(ztc, peers);
        if (!_z_transport_batch_hold_tx_mutex()) {
            _z_transport_tx_mutex_unlock(ztc);
        }
        return ret;
#endif
    }
    return _Z_RES_OK;
#else
    _ZP_UNUSED(ztc);
    _ZP_UNUSED(cong_ctrl);
    _ZP_UNUSED(peers);
    return _Z_RES_OK;
#endif
}

/**
 * This function is unsafe because it operates in potentially concurrent data.
 * Make sure that the following mutexes are locked before calling this function:
 *  - ztu->mutex_tx
 */
void __unsafe_z_prepare_wbuf(_z_wbuf_t *buf, uint8_t link_flow_capability) {
    _z_wbuf_reset(buf);

    switch (link_flow_capability) {
        // Stream capable links
        case Z_LINK_CAP_FLOW_STREAM:
            for (uint8_t i = 0; i < _Z_MSG_LEN_ENC_SIZE; i++) {
                _z_wbuf_put(buf, 0, i);
            }
            _z_wbuf_set_wpos(buf, _Z_MSG_LEN_ENC_SIZE);
            break;
        // Datagram capable links
        case Z_LINK_CAP_FLOW_DATAGRAM:
        default:
            break;
    }
}

/**
 * This function is unsafe because it operates in potentially concurrent data.
 * Make sure that the following mutexes are locked before calling this function:
 *  - ztu->mutex_tx
 */
void __unsafe_z_finalize_wbuf(_z_wbuf_t *buf, uint8_t link_flow_capability) {
    switch (link_flow_capability) {
        // Stream capable links
        case Z_LINK_CAP_FLOW_STREAM: {
            size_t len = _z_wbuf_len(buf) - _Z_MSG_LEN_ENC_SIZE;
            // Encode the u16 size as little endian
            _z_wbuf_put(buf, _z_get_u16_lsb((uint_fast16_t)len), 0);
            _z_wbuf_put(buf, _z_get_u16_msb((uint_fast16_t)len), 1);
            break;
        }
        // Datagram capable links
        case Z_LINK_CAP_FLOW_DATAGRAM:
        default:
            break;
    }
}

z_result_t _z_send_t_msg(_z_transport_t *zt, const _z_transport_message_t *t_msg) {
    z_result_t ret = _Z_RES_OK;
    switch (zt->_type) {
        case _Z_TRANSPORT_UNICAST_TYPE:
            ret = _z_transport_tx_send_t_msg(&zt->_transport._unicast._common, t_msg, NULL);
            break;
        case _Z_TRANSPORT_MULTICAST_TYPE:
            ret = _z_transport_tx_send_t_msg(&zt->_transport._multicast._common, t_msg, NULL);
            break;
        case _Z_TRANSPORT_RAWETH_TYPE:
            ret = _z_raweth_send_t_msg(&zt->_transport._raweth._common, t_msg);
            break;
        default:
            _Z_ERROR_LOG(_Z_ERR_TRANSPORT_NOT_AVAILABLE);
            ret = _Z_ERR_TRANSPORT_NOT_AVAILABLE;
            break;
    }
    return ret;
}

z_result_t _z_link_send_t_msg(const _z_link_t *zl, const _z_transport_message_t *t_msg, _z_sys_net_socket_t *socket) {
    z_result_t ret = _Z_RES_OK;

    // Create and prepare the buffer to serialize the message on
    uint16_t mtu = (zl->_mtu < Z_BATCH_UNICAST_SIZE) ? zl->_mtu : Z_BATCH_UNICAST_SIZE;
    _z_wbuf_t wbf = _z_wbuf_make(mtu, false);
    if (_z_wbuf_capacity(&wbf) != mtu) {
        _Z_ERROR_LOG(_Z_ERR_SYSTEM_OUT_OF_MEMORY);
        return _Z_ERR_SYSTEM_OUT_OF_MEMORY;
    }

    switch (zl->_cap._flow) {
        case Z_LINK_CAP_FLOW_STREAM:
            for (uint8_t i = 0; i < _Z_MSG_LEN_ENC_SIZE; i++) {
                _z_wbuf_put(&wbf, 0, i);
            }
            _z_wbuf_set_wpos(&wbf, _Z_MSG_LEN_ENC_SIZE);
            break;
        case Z_LINK_CAP_FLOW_DATAGRAM:
            break;
        default:
            _Z_ERROR_LOG(_Z_ERR_GENERIC);
            ret = _Z_ERR_GENERIC;
            break;
    }
    // Encode the session message
    ret = _z_transport_message_encode(&wbf, t_msg);
    if (ret == _Z_RES_OK) {
        switch (zl->_cap._flow) {
            case Z_LINK_CAP_FLOW_STREAM: {
                // Write the message length in the reserved space if needed
                size_t len = _z_wbuf_len(&wbf) - _Z_MSG_LEN_ENC_SIZE;
                for (uint8_t i = 0; i < _Z_MSG_LEN_ENC_SIZE; i++) {
                    _z_wbuf_put(&wbf, (uint8_t)((len >> (uint8_t)8 * i) & (uint8_t)0xFF), i);
                }
                break;
            }
            case Z_LINK_CAP_FLOW_DATAGRAM:
                break;
            default:
                _Z_ERROR_LOG(_Z_ERR_GENERIC);
                ret = _Z_ERR_GENERIC;
                break;
        }
        // Send the wbuf on the socket
        ret = _z_link_send_wbuf(zl, &wbf, socket);
    }
    _z_wbuf_clear(&wbf);

    return ret;
}

z_result_t __unsafe_z_serialize_zenoh_fragment(_z_wbuf_t *dst, _z_wbuf_t *src, z_reliability_t reliability, size_t sn,
                                               bool first) {
    z_result_t ret = _Z_RES_OK;

    // Assume first that this is not the final fragment
    bool is_final = false;
    do {
        size_t w_pos = _z_wbuf_get_wpos(dst);  // Mark the buffer for the writing operation

        _z_transport_message_t f_hdr = _z_t_msg_make_fragment_header(sn, reliability, is_final, first, false);
        ret = _z_transport_message_encode(dst, &f_hdr);  // Encode the frame header
        if (ret == _Z_RES_OK) {
            size_t space_left = _z_wbuf_space_left(dst);
            size_t bytes_left = _z_wbuf_len(src);

            if ((is_final == false) && (bytes_left <= space_left)) {  // Check if it is really the final fragment
                _z_wbuf_set_wpos(dst, w_pos);                         // Revert the buffer
                is_final = true;  // It is really the finally fragment, reserialize the header
                continue;
            }

            size_t to_copy = (bytes_left <= space_left) ? bytes_left : space_left;  // Compute bytes to write
            ret = _z_wbuf_siphon(dst, src, to_copy);                                // Write the fragment
        }
        break;
    } while (1);

    return ret;
}

z_result_t _z_send_n_msg(_z_session_t *zn, const _z_network_message_t *z_msg, z_reliability_t reliability,
                         z_congestion_control_t cong_ctrl, void *peer) {
#if defined(Z_TEST_HOOKS)
    if (_z_send_n_msg_override != NULL) {
        bool handled = false;
        z_result_t override_ret = _z_send_n_msg_override(zn, z_msg, reliability, cong_ctrl, peer, &handled);
        if (handled) {
            return override_ret;
        }
    }
#endif
    z_result_t ret = _Z_RES_OK;
    /* nano-ros issue 0899 -- the send dereferences resources a teardown
     * (`_zp_unicast_failed`, the reconnect) frees, so it holds the transport
     * alive for its whole duration. Issue 2596 -- it holds a USE of the
     * transport, not `_mutex_transport`: the exclusive hold serialised every
     * send behind a slow link write, which made TX_SPLIT_LOCK's detached batch
     * write stall the publishers it existed to free. A teardown now waits for
     * the uses to drain (`_z_session_transport_teardown`). An outage still
     * fails a send at once: `use_begin` refuses while `_tp_ready` is false,
     * without waiting for the reconnect that holds `_mutex_transport`. */
    ret = _z_session_transport_use_begin(zn);
    if (ret != _Z_RES_OK) {
        return ret;
    }
    // Call transport function
    switch (zn->_tp._type) {
        case _Z_TRANSPORT_UNICAST_TYPE: {
            _z_transport_common_t *ztc = &zn->_tp._transport._unicast._common;
            // nano-ros (RFC-0134 D2): one remote end, written through the link.
            if (_z_transport_unicast_is_point_to_point(&zn->_tp._transport._unicast, zn->_mode)) {
                ret = _z_transport_tx_send_n_msg(ztc, z_msg, reliability, cong_ctrl, NULL);
            } else if (!_z_transport_peer_unicast_slist_is_empty(zn->_tp._transport._unicast._peers)) {
                if (!_z_transport_batch_hold_peer_mutex()) {
                    _z_transport_peer_mutex_lock(ztc);
                }
                if (peer == NULL) {
                    ret = _z_transport_tx_send_n_msg(ztc, z_msg, reliability, cong_ctrl,
                                                     zn->_tp._transport._unicast._peers);
                } else {
                    // Send to a single peer, convert to peer list
                    _z_transport_peer_unicast_slist_t *dst_list = _z_transport_peer_unicast_slist_push_empty(NULL);
                    if (dst_list != NULL) {
                        memcpy(_z_transport_peer_unicast_slist_value(dst_list), (_z_transport_peer_unicast_t *)peer,
                               sizeof(_z_transport_peer_unicast_t));
                        // Send message
                        ret = _z_transport_tx_send_n_msg(ztc, z_msg, reliability, cong_ctrl, dst_list);
                        z_free(dst_list);
                    }
                }
                if (!_z_transport_batch_hold_peer_mutex()) {
                    _z_transport_peer_mutex_unlock(ztc);
                }
            }
        } break;
        case _Z_TRANSPORT_MULTICAST_TYPE:
            ret =
                _z_transport_tx_send_n_msg(&zn->_tp._transport._multicast._common, z_msg, reliability, cong_ctrl, NULL);
            break;
        case _Z_TRANSPORT_RAWETH_TYPE:
            ret = _z_raweth_send_n_msg(zn, z_msg, reliability, cong_ctrl);
            break;
        default:
            _Z_ERROR_LOG(_Z_ERR_TRANSPORT_NOT_AVAILABLE);
            ret = _Z_ERR_TRANSPORT_NOT_AVAILABLE;
            break;
    }
    _z_session_transport_use_end(zn);
    return ret;
}

z_result_t _z_send_n_batch(_z_session_t *zn, z_congestion_control_t cong_ctrl) {
    z_result_t ret = _Z_RES_OK;
    /* nano-ros issue 0899 -- the send dereferences resources a teardown
     * (`_zp_unicast_failed`, the reconnect) frees, so it holds the transport
     * alive for its whole duration. Issue 2596 -- it holds a USE of the
     * transport, not `_mutex_transport`: the exclusive hold serialised every
     * send behind a slow link write, which made TX_SPLIT_LOCK's detached batch
     * write stall the publishers it existed to free. A teardown now waits for
     * the uses to drain (`_z_session_transport_teardown`). An outage still
     * fails a send at once: `use_begin` refuses while `_tp_ready` is false,
     * without waiting for the reconnect that holds `_mutex_transport`. */
    ret = _z_session_transport_use_begin(zn);
    if (ret != _Z_RES_OK) {
        return ret;
    }
    // Call transport function
    switch (zn->_tp._type) {
        case _Z_TRANSPORT_UNICAST_TYPE:
            // nano-ros (RFC-0134 D2): one remote end, written through the link.
            if (_z_transport_unicast_is_point_to_point(&zn->_tp._transport._unicast, zn->_mode)) {
                ret = _z_transport_tx_send_n_batch(&zn->_tp._transport._unicast._common, cong_ctrl, NULL);
            } else if (!_z_transport_peer_unicast_slist_is_empty(zn->_tp._transport._unicast._peers)) {
                _z_transport_peer_mutex_lock(&zn->_tp._transport._unicast._common);
                ret = _z_transport_tx_send_n_batch(&zn->_tp._transport._unicast._common, cong_ctrl,
                                                   zn->_tp._transport._unicast._peers);
                _z_transport_peer_mutex_unlock(&zn->_tp._transport._unicast._common);
            }

            break;
        case _Z_TRANSPORT_MULTICAST_TYPE:
            ret = _z_transport_tx_send_n_batch(&zn->_tp._transport._multicast._common, cong_ctrl, NULL);
            break;
        case _Z_TRANSPORT_RAWETH_TYPE:
            _Z_INFO("Batching not yet supported on raweth transport");
            _Z_ERROR_LOG(_Z_ERR_TRANSPORT_TX_FAILED);
            ret = _Z_ERR_TRANSPORT_TX_FAILED;
            break;
        default:
            _Z_ERROR_LOG(_Z_ERR_TRANSPORT_NOT_AVAILABLE);
            ret = _Z_ERR_TRANSPORT_NOT_AVAILABLE;
            break;
    }
    _z_session_transport_use_end(zn);
    return ret;
}
