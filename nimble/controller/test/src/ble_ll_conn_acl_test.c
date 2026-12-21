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
#include <nimble/hci_common.h>
#include <nimble/transport.h>
#include <testutil/testutil.h>
#include <controller/ble_ll.h>
#include <controller/ble_ll_conn.h>
#include <controller/ble_ll_sched.h>
#include <controller/ble_ll_tmr.h>
#include "ble_ll_conn_priv.h"

#define TEST_CONN_ITVL    (0x0028)
#define TEST_CONN_TIMEOUT (0x0100)
#define TEST_HOST_ACL_LEN (27)
#define TEST_PYLD_LEN     (100)
#define TEST_MAX_ACL      (16)

/* HCI ACL data packets sent to host */
static struct os_mbuf *test_acl[TEST_MAX_ACL];
static int test_acl_num;

/* Host side of HCI transport, there is no host in controller tests */
void
ble_transport_hs_init(void)
{
}

int
ble_transport_to_hs_evt_impl(void *buf)
{
    ble_transport_free(buf);

    return 0;
}

int
ble_transport_to_hs_acl_impl(struct os_mbuf *om)
{
    TEST_ASSERT_FATAL(test_acl_num < TEST_MAX_ACL);
    test_acl[test_acl_num++] = om;

    return 0;
}

int
ble_transport_to_hs_iso_impl(struct os_mbuf *om)
{
    os_mbuf_free_chain(om);

    return 0;
}

#if MYNEWT_VAL(BLE_LL_CFG_FEAT_CTRL_TO_HOST_FLOW_CONTROL)

extern struct ble_ll_conn_sm *g_ble_ll_conn_cur_sm;
int ble_ll_conn_rx_isr_end(uint8_t *rxbuf, struct ble_mbuf_hdr *rxhdr);

static void
test_acl_flush(void)
{
    int i;

    for (i = 0; i < test_acl_num; i++) {
        os_mbuf_free_chain(test_acl[i]);
    }
    test_acl_num = 0;
}

static void
test_ll_events_run(void)
{
    struct ble_npl_event *ev;

    while ((ev = ble_npl_eventq_get(&g_ble_ll_data.ll_evq, 0))) {
        ble_npl_event_run(ev);
    }
}

static void
test_hci_cmd(uint16_t ocf, const void *data, uint8_t len)
{
    struct ble_hci_cmd *cmd;

    /* Buffer is reused for response, which host may not free as it is not
     * running here. There is only one command buffer so use event one.
     */
    cmd = ble_transport_alloc_evt(0);
    TEST_ASSERT_FATAL(cmd != NULL);

    cmd->opcode = htole16(BLE_HCI_OP(BLE_HCI_OGF_CTLR_BASEBAND, ocf));
    cmd->length = len;
    memcpy(cmd->data, data, len);

    ble_transport_to_ll_cmd_impl(cmd);
    test_ll_events_run();
}

static void
test_host_buf_size(uint16_t acl_len, uint16_t acl_num)
{
    struct ble_hci_cb_host_buf_size_cp cmd = {
        .acl_data_len = htole16(acl_len),
        .sco_data_len = 0,
        .acl_num = htole16(acl_num),
        .sco_num = 0,
    };

    test_hci_cmd(BLE_HCI_OCF_CB_HOST_BUF_SIZE, &cmd, sizeof(cmd));
}

static void
test_flow_control_enable(void)
{
    uint8_t enable = 1;

    test_hci_cmd(BLE_HCI_OCF_CB_SET_CTLR_TO_HOST_FC, &enable, sizeof(enable));
}

static void
test_host_num_comp_pkts(uint16_t conn_handle, uint16_t count)
{
    uint8_t cmd[5];

    cmd[0] = 1;
    put_le16(&cmd[1], conn_handle);
    put_le16(&cmd[3], count);

    test_hci_cmd(BLE_HCI_OCF_CB_HOST_NUM_COMP_PKTS, cmd, sizeof(cmd));
}

static struct ble_ll_conn_sm *
test_conn_create(void)
{
    struct ble_ll_conn_sm *connsm;

    /* Packets left by a failed test */
    test_acl_flush();

    connsm = ble_ll_conn_sm_get();
    TEST_ASSERT_FATAL(connsm != NULL);

    connsm->conn_role = BLE_LL_CONN_ROLE_CENTRAL;
    ble_ll_conn_sm_new(connsm);

    connsm->conn_state = BLE_LL_CONN_STATE_ESTABLISHED;
    connsm->conn_itvl = TEST_CONN_ITVL;
    ble_ll_conn_itvl_to_ticks(connsm->conn_itvl, &connsm->conn_itvl_ticks,
                              &connsm->conn_itvl_usecs);
    connsm->supervision_tmo = TEST_CONN_TIMEOUT;
    memset(connsm->chan_map, 0xff, BLE_LL_CHAN_MAP_LEN - 1);
    connsm->chan_map[BLE_LL_CHAN_MAP_LEN - 1] = 0x1f;
    connsm->chan_map_used = BLE_PHY_NUM_DATA_CHANS;
    connsm->hop_inc = 5;
    connsm->anchor_point = ble_ll_tmr_get();
    connsm->last_rxd_pdu_cputime = connsm->anchor_point;

    return connsm;
}

static void
test_pyld_fill(uint8_t *pyld, uint16_t len)
{
    uint16_t i;

    for (i = 0; i < len; i++) {
        pyld[i] = i;
    }
}

/*
 * Data channel PDU with new SN received by the radio. Returns the PDU passed
 * to LL if it is acked, NULL otherwise.
 */
static struct os_mbuf *
test_rx_isr_end(struct ble_ll_conn_sm *connsm, uint8_t llid, uint8_t len)
{
    uint32_t rxbuf[(BLE_LL_PDU_HDR_LEN + 255 + 3) / 4];
    struct os_mbuf_pkthdr *pkthdr;
    struct ble_mbuf_hdr rxhdr;
    struct os_mbuf *om;
    uint8_t *buf;
    uint8_t nesn;

    buf = (uint8_t *)rxbuf;
    buf[0] = llid | (connsm->next_exp_seqnum ? BLE_LL_DATA_HDR_SN_MASK : 0);
    buf[1] = len;
    test_pyld_fill(&buf[2], len);

    memset(&rxhdr, 0, sizeof(rxhdr));
    rxhdr.rxinfo.flags = BLE_MBUF_HDR_F_CRC_OK;
    rxhdr.rxinfo.handle = connsm->conn_handle;
    rxhdr.beg_cputime = ble_ll_tmr_get();

    nesn = connsm->next_exp_seqnum;
    g_ble_ll_conn_cur_sm = connsm;
    ble_ll_conn_rx_isr_end(buf, &rxhdr);

    om = NULL;
    pkthdr = STAILQ_FIRST(&g_ble_ll_data.ll_rx_pkt_q);
    if (pkthdr) {
        STAILQ_REMOVE_HEAD(&g_ble_ll_data.ll_rx_pkt_q, omp_next);
        om = OS_MBUF_PKTHDR_TO_MBUF(pkthdr);
        memcpy(BLE_MBUF_HDR_PTR(om), &rxhdr, sizeof(rxhdr));
    }

    TEST_ASSERT((om != NULL) == (nesn != connsm->next_exp_seqnum));

    return om;
}

/* Received PDU processed by LL, at the end of the connection event */
static void
test_rx_ll(struct ble_ll_conn_sm *connsm, struct os_mbuf *om)
{
    if (om) {
        ble_ll_conn_rx_data_pdu(om, BLE_MBUF_HDR_PTR(om));
    }

    /* Connection event is over, next one is not run here */
    test_ll_events_run();
    ble_ll_sched_rmv_elem(&connsm->conn_sch);
}

/*
 * Data channel PDU with new SN received by the radio. Returns true if the PDU
 * is acked, then it is processed by LL as well.
 */
static bool
test_rx_isr(struct ble_ll_conn_sm *connsm, uint8_t llid, uint8_t len)
{
    struct os_mbuf *om;

    om = test_rx_isr_end(connsm, llid, len);
    test_rx_ll(connsm, om);

    return om != NULL;
}

/* Data channel PDU from the peer, new SN, CRC ok */
static struct os_mbuf *
test_rx_pdu_make(struct ble_ll_conn_sm *connsm, uint8_t llid, uint8_t len)
{
    struct ble_mbuf_hdr *hdr;
    struct os_mbuf *om;

    om = os_msys_get_pkthdr(BLE_LL_PDU_HDR_LEN + len,
                            sizeof(struct ble_mbuf_hdr));
    TEST_ASSERT_FATAL(om != NULL);

    hdr = BLE_MBUF_HDR_PTR(om);
    memset(hdr, 0, sizeof(*hdr));
    hdr->rxinfo.flags = BLE_MBUF_HDR_F_CRC_OK;
    hdr->rxinfo.handle = connsm->conn_handle;

    /* Leading space for HCI ACL data packet header */
    om->om_data += BLE_HCI_DATA_HDR_SZ;

    TEST_ASSERT_FATAL(os_mbuf_extend(om, BLE_LL_PDU_HDR_LEN + len) != NULL);
    om->om_data[0] = llid | (connsm->last_rxd_sn ? 0 : BLE_LL_DATA_HDR_SN_MASK);
    om->om_data[1] = len;
    test_pyld_fill(&om->om_data[2], len);

    return om;
}

/* Data channel PDU from the peer, new SN, CRC ok, processed by LL */
static void
test_rx_data_pdu(struct ble_ll_conn_sm *connsm, uint8_t llid, uint8_t len)
{
    struct os_mbuf *om;

    om = test_rx_pdu_make(connsm, llid, len);
    ble_ll_conn_rx_data_pdu(om, BLE_MBUF_HDR_PTR(om));
}

/*
 * Checks HCI ACL data packets that carry L2CAP data of test_pyld_fill()
 * received in single PDU.
 */
static void
test_acl_check(struct ble_ll_conn_sm *connsm, uint8_t first_pb, uint16_t len)
{
    uint8_t pyld[TEST_HOST_ACL_LEN];
    uint8_t exp[255];
    uint16_t offset;
    uint16_t hdr;
    uint16_t acl_len;
    uint8_t pb;
    int i;

    test_pyld_fill(exp, len);

    TEST_ASSERT_FATAL(test_acl_num ==
                      (len + TEST_HOST_ACL_LEN - 1) / TEST_HOST_ACL_LEN);

    offset = 0;
    for (i = 0; i < test_acl_num; i++) {
        TEST_ASSERT_FATAL(OS_MBUF_PKTLEN(test_acl[i]) >= BLE_HCI_DATA_HDR_SZ);
        hdr = get_le16(test_acl[i]->om_data);
        acl_len = get_le16(test_acl[i]->om_data + 2);
        pb = BLE_HCI_DATA_PB(hdr);

        TEST_ASSERT(BLE_HCI_DATA_HANDLE(hdr) == connsm->conn_handle);
        TEST_ASSERT(pb == (i ? BLE_HCI_PB_MIDDLE : first_pb));
        TEST_ASSERT(acl_len == min(TEST_HOST_ACL_LEN, len - offset));
        TEST_ASSERT_FATAL(OS_MBUF_PKTLEN(test_acl[i]) ==
                          BLE_HCI_DATA_HDR_SZ + acl_len);

        os_mbuf_copydata(test_acl[i], BLE_HCI_DATA_HDR_SZ, acl_len, pyld);
        TEST_ASSERT(memcmp(pyld, &exp[offset], acl_len) == 0);

        offset += acl_len;
    }

    test_acl_flush();
}

/*
 * L2CAP data longer than Host_ACL_Data_Packet_Length shall be sent to host
 * in several HCI ACL data packets. Data that fit in single packet are sent
 * in single packet, as when host did not give its buffer size.
 */
TEST_CASE_SELF(test_ll_conn_acl_host_len)
{
    struct ble_ll_conn_sm *connsm;

    test_host_buf_size(TEST_HOST_ACL_LEN, 10);
    connsm = test_conn_create();

    test_rx_data_pdu(connsm, BLE_LL_LLID_DATA_START, TEST_PYLD_LEN);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_PYLD_LEN);

    test_rx_data_pdu(connsm, BLE_LL_LLID_DATA_FRAG, TEST_PYLD_LEN);
    test_acl_check(connsm, BLE_HCI_PB_MIDDLE, TEST_PYLD_LEN);

    test_rx_data_pdu(connsm, BLE_LL_LLID_DATA_START, TEST_HOST_ACL_LEN);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_HOST_ACL_LEN);

    test_rx_data_pdu(connsm, BLE_LL_LLID_DATA_FRAG, TEST_HOST_ACL_LEN + 1);
    test_acl_check(connsm, BLE_HCI_PB_MIDDLE, TEST_HOST_ACL_LEN + 1);
}

/*
 * With flow control enabled, each HCI ACL data packet sent to host takes
 * one credit. The rest of an acked PDU waits for credits, and the peer's next
 * data is not acked meanwhile.
 */
TEST_CASE_SELF(test_ll_conn_acl_host_len_flow_control)
{
    struct ble_ll_conn_sm *connsm;

    test_host_buf_size(TEST_HOST_ACL_LEN, 5);
    test_flow_control_enable();
    connsm = test_conn_create();

    TEST_ASSERT(test_rx_isr(connsm, BLE_LL_LLID_DATA_START, TEST_PYLD_LEN));
    TEST_ASSERT(connsm->cth_flow_pending == 4);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_PYLD_LEN);

    /* 1 credit left: first packet is sent, the rest waits */
    TEST_ASSERT(test_rx_isr(connsm, BLE_LL_LLID_DATA_START, TEST_PYLD_LEN));
    TEST_ASSERT(connsm->cth_flow_pending == 5);
    TEST_ASSERT(test_acl_num == 1);

    TEST_ASSERT(!test_rx_isr(connsm, BLE_LL_LLID_DATA_START, TEST_HOST_ACL_LEN));
    TEST_ASSERT(test_acl_num == 1);

    test_host_num_comp_pkts(connsm->conn_handle, 5);
    TEST_ASSERT(connsm->cth_flow_pending == 3);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_PYLD_LEN);

    TEST_ASSERT(test_rx_isr(connsm, BLE_LL_LLID_DATA_START, TEST_HOST_ACL_LEN));
    TEST_ASSERT(connsm->cth_flow_pending == 4);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_HOST_ACL_LEN);
}

/* PDU that needs more packets than host buffers is sent as host frees them */
TEST_CASE_SELF(test_ll_conn_acl_host_len_one_buffer)
{
    struct ble_ll_conn_sm *connsm;
    int i;

    test_host_buf_size(TEST_HOST_ACL_LEN, 1);
    test_flow_control_enable();
    connsm = test_conn_create();

    TEST_ASSERT_FATAL(test_rx_isr(connsm, BLE_LL_LLID_DATA_START, 251));
    for (i = 1; i < 10; i++) {
        TEST_ASSERT_FATAL(test_acl_num == i, "%d packets", test_acl_num);
        test_host_num_comp_pkts(connsm->conn_handle, 1);
    }
    TEST_ASSERT(connsm->cth_flow_pending == 1);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, 251);
}

/* Acked PDU is kept, not lost, while there are no buffers for its packets */
TEST_CASE_SELF(test_ll_conn_acl_host_len_no_mbuf)
{
    STAILQ_HEAD(, os_mbuf_pkthdr) taken;
    struct ble_ll_conn_sm *connsm;
    struct os_mbuf_pkthdr *pkthdr;
    struct os_mbuf *om;
    struct os_mbuf *m;

    test_host_buf_size(TEST_HOST_ACL_LEN, 10);
    test_flow_control_enable();
    connsm = test_conn_create();

    om = test_rx_pdu_make(connsm, BLE_LL_LLID_DATA_START, TEST_PYLD_LEN);

    STAILQ_INIT(&taken);
    while ((m = os_msys_get_pkthdr(0, 0)) ||
           (m = os_msys_get_pkthdr(BLE_HCI_DATA_HDR_SZ + TEST_HOST_ACL_LEN,
                                   sizeof(struct ble_mbuf_hdr)))) {
        STAILQ_INSERT_TAIL(&taken, OS_MBUF_PKTHDR(m), omp_next);
    }

    ble_ll_conn_rx_data_pdu(om, BLE_MBUF_HDR_PTR(om));
    TEST_ASSERT(test_acl_num == 0);

    while ((pkthdr = STAILQ_FIRST(&taken))) {
        STAILQ_REMOVE_HEAD(&taken, omp_next);
        os_mbuf_free_chain(OS_MBUF_PKTHDR_TO_MBUF(pkthdr));
    }

    /* LL tries again when host returns credits */
    test_host_num_comp_pkts(connsm->conn_handle, 0);
    test_acl_check(connsm, BLE_HCI_PB_FIRST_FLUSH, TEST_PYLD_LEN);
}

/* Credits match the packets sent if host buffer size changes meanwhile */
TEST_CASE_SELF(test_ll_conn_acl_host_len_changed)
{
    struct ble_ll_conn_sm *connsm;
    struct os_mbuf *om;

    test_host_buf_size(TEST_HOST_ACL_LEN, 5);
    test_flow_control_enable();
    connsm = test_conn_create();

    om = test_rx_isr_end(connsm, BLE_LL_LLID_DATA_START, TEST_PYLD_LEN);
    TEST_ASSERT_FATAL(om != NULL);

    test_host_buf_size(TEST_PYLD_LEN, 5);
    test_rx_ll(connsm, om);

    TEST_ASSERT(test_acl_num == 1);
    TEST_ASSERT(connsm->cth_flow_pending == 1, "%d pending",
                connsm->cth_flow_pending);
    test_acl_flush();
}

TEST_SUITE(ble_ll_conn_acl_test_suite)
{
    test_ll_conn_acl_host_len();
    test_ll_conn_acl_host_len_flow_control();
    test_ll_conn_acl_host_len_one_buffer();
    test_ll_conn_acl_host_len_no_mbuf();
    test_ll_conn_acl_host_len_changed();
}

#else

TEST_SUITE(ble_ll_conn_acl_test_suite)
{
}

#endif
