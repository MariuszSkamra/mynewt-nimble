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

#include "testutil/testutil.h"
#include "ble_hs_test.h"
#include "ble_hs_test_util.h"

#if MYNEWT_VAL(BLE_EATT_CHAN_NUM) > 1

#define BLE_EATT_TEST_CONN_HANDLE (2)

/* The peer connects two EATT bearers on the encrypted link */
static void
ble_eatt_test_util_two_bearers(void)
{
    uint8_t buf[sizeof(struct ble_l2cap_sig_credit_base_connect_req) +
                2 * sizeof(uint16_t)];
    struct ble_l2cap_sig_credit_base_connect_req *req = (void *)buf;
    struct ble_hs_conn *conn;
    int rc;

    ble_hs_test_util_init();
    ble_hs_test_util_create_conn(BLE_EATT_TEST_CONN_HANDLE,
                                 ((uint8_t[]){ 1, 2, 3, 4, 5, 6 }), NULL,
                                 NULL);

    ble_hs_lock();
    conn = ble_hs_conn_find(BLE_EATT_TEST_CONN_HANDLE);
    TEST_ASSERT_FATAL(conn != NULL);
    conn->bhc_sec_state.encrypted = 1;
    ble_hs_unlock();

    req->psm = htole16(BLE_EATT_PSM);
    req->mtu = htole16(MYNEWT_VAL(BLE_EATT_MTU));
    req->mps = htole16(MYNEWT_VAL(BLE_L2CAP_COC_MPS));
    req->credits = htole16(10);
    req->scids[0] = htole16(0x0040);
    req->scids[1] = htole16(0x0041);
    rc = ble_hs_test_util_inject_rx_l2cap_sig(
        BLE_EATT_TEST_CONN_HANDLE, BLE_L2CAP_SIG_OP_CREDIT_CONNECT_REQ, 1,
        req, sizeof(buf));
    TEST_ASSERT_FATAL(rc == 0);
}

/*
 * Two procedures of the same type run on two bearers. The one started second
 * ends first: its bearer is the one freed, not the other's.
 */
TEST_CASE_SELF(ble_eatt_test_release_by_cid)
{
    uint16_t cid1;
    uint16_t cid2;

    ble_eatt_test_util_two_bearers();

    cid1 = ble_eatt_get_available_chan_cid(BLE_EATT_TEST_CONN_HANDLE,
                                           BLE_GATT_OP_DUMMY);
    cid2 = ble_eatt_get_available_chan_cid(BLE_EATT_TEST_CONN_HANDLE,
                                           BLE_GATT_OP_DUMMY);
    TEST_ASSERT_FATAL(cid1 != BLE_L2CAP_CID_ATT);
    TEST_ASSERT_FATAL(cid2 != BLE_L2CAP_CID_ATT);
    TEST_ASSERT_FATAL(cid1 != cid2);

    ble_eatt_release_chan(BLE_EATT_TEST_CONN_HANDLE, cid2);

    /* The second bearer is free again, the first is still busy */
    TEST_ASSERT(ble_eatt_get_available_chan_cid(BLE_EATT_TEST_CONN_HANDLE,
                                                BLE_GATT_OP_DUMMY) == cid2);
    TEST_ASSERT(ble_eatt_get_available_chan_cid(BLE_EATT_TEST_CONN_HANDLE,
                                                BLE_GATT_OP_DUMMY) ==
                BLE_L2CAP_CID_ATT);

    ble_eatt_release_chan(BLE_EATT_TEST_CONN_HANDLE, cid1);
    ble_eatt_release_chan(BLE_EATT_TEST_CONN_HANDLE, cid2);
}

TEST_SUITE(ble_eatt_test_suite)
{
    ble_eatt_test_release_by_cid();
}

#endif
