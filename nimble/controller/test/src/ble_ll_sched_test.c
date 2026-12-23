/*
 * Licensed to the Apache Software Foundation (ASF) under one
 * or more contributor license agreements.  See the NOTICE file
 * distributed with this work for additional information
 * regarding copyright ownership.  The ASF licenses this file
 * to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance
 * with the License.  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing,
 * software distributed under the License is distributed on an
 * "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY
 * KIND, either express or implied.  See the License for the
 * specific language governing permissions and limitations
 * under the License.
 */

#include <stdint.h>
#include <string.h>
#include <controller/ble_ll.h>
#include <controller/ble_ll_conn.h>
#include <controller/ble_ll_sched.h>
#include <controller/ble_ll_tmr.h>
#include <testutil/testutil.h>

static int
test_sched_cb(struct ble_ll_sched_item *sch)
{
    return BLE_LL_SCHED_STATE_DONE;
}

static struct ble_ll_conn_sm test_connsm;

static void
test_conn_and_big_set(struct ble_ll_sched_item *big)
{
    struct ble_ll_conn_sm *connsm = &test_connsm;
    uint32_t start;

    start = ble_ll_tmr_get() + ble_ll_tmr_u2t(10000000);

    memset(big, 0, sizeof(*big));
    big->sched_type = BLE_LL_SCHED_TYPE_BIG;
    big->sched_cb = test_sched_cb;
    big->start_time = start;
    big->end_time = start + ble_ll_tmr_u2t(5000);

    memset(connsm, 0, sizeof(*connsm));
    connsm->conn_role = BLE_LL_CONN_ROLE_CENTRAL;
    connsm->conn_state = BLE_LL_CONN_STATE_ESTABLISHED;
    connsm->conn_itvl = 24;
    connsm->supervision_tmo = 200;
    connsm->anchor_point = start + ble_ll_tmr_u2t(2000);
    connsm->last_rxd_pdu_cputime = connsm->anchor_point;
    connsm->ce_end_time = connsm->anchor_point + ble_ll_tmr_u2t(1250);
    connsm->conn_sch.sched_type = BLE_LL_SCHED_TYPE_CONN;
    connsm->conn_sch.sched_cb = test_sched_cb;
    connsm->conn_sch.cb_arg = connsm;
}

/* A connection event does not preempt a BIG event */
TEST_CASE_SELF(test_ll_sched_conn_overlaps_big)
{
    struct ble_ll_sched_item big;
    int rc;

    test_conn_and_big_set(&big);
    rc = ble_ll_sched_iso_big(&big, 0, 1);
    TEST_ASSERT_FATAL(rc == 0);

    rc = ble_ll_sched_conn_reschedule(&test_connsm);
    TEST_ASSERT(rc != 0);
    TEST_ASSERT(!test_connsm.conn_sch.enqueued);
    TEST_ASSERT(big.enqueued);

    ble_ll_sched_rmv_elem(&big);
}

/* A BIG event preempts a connection event only if the connection is not
 * starving
 */
TEST_CASE_SELF(test_ll_sched_big_overlaps_starving_conn)
{
    struct ble_ll_sched_item big;
    uint32_t start_time;
    int rc;

    test_conn_and_big_set(&big);
    start_time = big.start_time;
    test_connsm.last_rxd_pdu_cputime -= ble_ll_tmr_u2t(1500000);
    rc = ble_ll_sched_conn_reschedule(&test_connsm);
    TEST_ASSERT_FATAL(rc == 0);

    rc = ble_ll_sched_iso_big(&big, 0, 1);
    TEST_ASSERT(rc != 0);
    TEST_ASSERT(!big.enqueued);
    TEST_ASSERT(big.start_time == start_time);
    TEST_ASSERT(test_connsm.conn_sch.enqueued);

    ble_ll_sched_rmv_elem(&test_connsm.conn_sch);
}

/* A starving connection takes a limited number of BIG events */
TEST_CASE_SELF(test_ll_sched_big_skip_limit)
{
    struct ble_ll_sched_item big;
    uint8_t skip_wait = 0;
    int skipped;
    int rc;
    int i;

    skipped = 0;
    for (i = 0; i < 20; i++) {
        test_conn_and_big_set(&big);
        test_connsm.last_rxd_pdu_cputime -= ble_ll_tmr_u2t(1500000);
        test_connsm.big_skip_wait = i ? skip_wait : 0;
        rc = ble_ll_sched_conn_reschedule(&test_connsm);
        TEST_ASSERT_FATAL(rc == 0);

        rc = ble_ll_sched_iso_big(&big, 0, 1);
        if (rc) {
            skipped++;
        }
        /* The first event goes to the connection */
        TEST_ASSERT((i > 0) || (rc != 0));

        skip_wait = test_connsm.big_skip_wait;
        ble_ll_sched_rmv_elem(&test_connsm.conn_sch);
        ble_ll_sched_rmv_elem(&big);
    }

    TEST_ASSERT(skipped == 4);
}

TEST_SUITE(ble_ll_sched_test_suite)
{
    test_ll_sched_conn_overlaps_big();
    test_ll_sched_big_overlaps_starving_conn();
    test_ll_sched_big_skip_limit();
}
