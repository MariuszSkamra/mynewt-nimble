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
#include <os/os_mbuf.h>
#include <nimble/ble.h>
#include <testutil/testutil.h>
#include <controller/ble_ll.h>
#include <controller/ble_ll_conn.h>
#include <controller/ble_ll_ctrl.h>
#include "ble_ll_conn_priv.h"

#define TEST_RSVD_OPCODE (0xff)

/* SN of the peer's last PDU */
static uint8_t test_peer_sn;

static struct ble_ll_conn_sm *
test_conn_create(void)
{
    struct ble_ll_conn_sm *connsm;

    connsm = ble_ll_conn_sm_get();
    TEST_ASSERT_FATAL(connsm != NULL);

    connsm->conn_role = BLE_LL_CONN_ROLE_PERIPHERAL;
    ble_ll_conn_sm_new(connsm);
    connsm->conn_state = BLE_LL_CONN_STATE_ESTABLISHED;
    test_peer_sn = 0;

    return connsm;
}

/* Data channel PDU from the peer after its last one was acked: other SN */
static void
test_rx_new(struct ble_ll_conn_sm *connsm, uint8_t llid, const uint8_t *pyld,
            uint8_t len)
{
    struct ble_mbuf_hdr *hdr;
    struct os_mbuf *om;
    uint8_t sn;

    om = os_msys_get_pkthdr(BLE_LL_PDU_HDR_LEN + len,
                            sizeof(struct ble_mbuf_hdr));
    TEST_ASSERT_FATAL(om != NULL);

    hdr = BLE_MBUF_HDR_PTR(om);
    memset(hdr, 0, sizeof(*hdr));
    hdr->rxinfo.flags = BLE_MBUF_HDR_F_CRC_OK;
    hdr->rxinfo.handle = connsm->conn_handle;

    test_peer_sn ^= BLE_LL_DATA_HDR_SN_MASK;
    sn = test_peer_sn;

    om->om_data[0] = llid | sn;
    om->om_data[1] = len;
    if (len) {
        memcpy(&om->om_data[2], pyld, len);
    }
    om->om_len = BLE_LL_PDU_HDR_LEN + len;
    OS_MBUF_PKTHDR(om)->omp_len = om->om_len;

    ble_ll_conn_rx_data_pdu(om, hdr);
}

/* Opcode of the next control PDU to send, 0 if none */
static uint8_t
test_txq_opcode(struct ble_ll_conn_sm *connsm)
{
    struct os_mbuf_pkthdr *pkthdr;
    struct os_mbuf *om;

    pkthdr = STAILQ_FIRST(&connsm->conn_txq);
    if (!pkthdr) {
        return 0;
    }
    om = OS_MBUF_PKTHDR_TO_MBUF(pkthdr);

    return om->om_data[0];
}

/*
 * The PDU after an invalid one is new: the invalid PDU was acked, so the
 * peer sends its next PDU with the other SN.
 */
static void
test_rx_after_invalid(uint8_t llid, uint8_t len)
{
    const uint8_t pyld[] = { 0x01, 0x02 };
    uint8_t opcode = TEST_RSVD_OPCODE;
    struct ble_ll_conn_sm *connsm;

    connsm = test_conn_create();

    /* An empty PDU first, any SN of the first PDU is new */
    test_rx_new(connsm, BLE_LL_LLID_DATA_FRAG, NULL, 0);

    test_rx_new(connsm, llid, pyld, len);
    TEST_ASSERT(test_txq_opcode(connsm) == 0);

    test_rx_new(connsm, BLE_LL_LLID_CTRL, &opcode, sizeof(opcode));
    TEST_ASSERT(test_txq_opcode(connsm) == BLE_LL_CTRL_UNKNOWN_RSP,
                "PDU after invalid PDU dropped as a duplicate");

    ble_ll_conn_end(connsm, BLE_ERR_CONN_TERM_LOCAL);
}

TEST_CASE_SELF(test_ll_conn_rx_after_rsvd_llid)
{
    test_rx_after_invalid(0, 2);
}

TEST_CASE_SELF(test_ll_conn_rx_after_empty_ctrl)
{
    test_rx_after_invalid(BLE_LL_LLID_CTRL, 0);
}

TEST_SUITE(ble_ll_conn_rx_test_suite)
{
    test_ll_conn_rx_after_rsvd_llid();
    test_ll_conn_rx_after_empty_ctrl();
}
