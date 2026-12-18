//
// Copyright (c) 2026 ZettaScale Technology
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

// nano-ros issue 7108 -- the write destination Z_FEATURE_MATCHED_ONLY_WIRE
// picks from a publisher's write filter. Built with the feature on (see
// CMakeLists.txt); the helper is header-inline, so this needs no library
// built with it.

#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "zenoh-pico/net/filtering.h"

#if Z_FEATURE_MATCHED_ONLY_WIRE == 1 && Z_FEATURE_INTEREST == 1 && Z_FEATURE_LOCAL_SUBSCRIBER == 1 && \
    Z_FEATURE_MULTI_THREAD == 1

static _z_write_filter_ctx_t g_ctx;
static _z_write_filter_t g_filter;
// Only its address is used: the helper asks whether a target list exists.
static int g_remote_target_marker;

static void set_matches(bool remote, size_t local) {
    g_ctx.targets = remote ? (_z_filter_target_slist_t *)&g_remote_target_marker : NULL;
    g_ctx.local_targets = local;
}

static z_locality_t destination(z_locality_t declared) { return _z_write_filter_destination(&g_filter, declared); }

int main(void) {
    memset(&g_ctx, 0, sizeof(g_ctx));
    memset(&g_filter, 0, sizeof(g_filter));
    g_filter.ctx._val = &g_ctx;

    // Only same-session subscribers match: the write stays in the session.
    set_matches(false, 1);
    assert(destination(Z_LOCALITY_ANY) == Z_LOCALITY_SESSION_LOCAL);
    set_matches(false, 3);
    assert(destination(Z_LOCALITY_ANY) == Z_LOCALITY_SESSION_LOCAL);

    // A remote match keeps the declared destination: local and wire.
    set_matches(true, 1);
    assert(destination(Z_LOCALITY_ANY) == Z_LOCALITY_ANY);
    set_matches(true, 0);
    assert(destination(Z_LOCALITY_ANY) == Z_LOCALITY_ANY);

    // No match at all: unchanged (the filter, not this helper, skips the write).
    set_matches(false, 0);
    assert(destination(Z_LOCALITY_ANY) == Z_LOCALITY_ANY);

    // A publisher declared remote-only is never narrowed to local.
    set_matches(false, 1);
    assert(destination(Z_LOCALITY_REMOTE) == Z_LOCALITY_REMOTE);
    // Nor is one already local-only changed.
    assert(destination(Z_LOCALITY_SESSION_LOCAL) == Z_LOCALITY_SESSION_LOCAL);

    printf("z_matched_only_wire_test: OK\n");
    return 0;
}

#else
int main(void) {
    printf("z_matched_only_wire_test: needs Z_FEATURE_MATCHED_ONLY_WIRE, INTEREST, LOCAL_SUBSCRIBER, MULTI_THREAD\n");
    return 1;
}
#endif
