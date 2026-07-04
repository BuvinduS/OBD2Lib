#include <unity.h>
#include <cstring>
#include "OBD2.h"
#include "OBDPids.h"
#include "IsoTpConstants.h"
#include "transports/MockTransport.h"

using namespace obd;

// ---- Fake clock (see test_obd2_parsing.cpp for rationale -- duplicated
// here since each PlatformIO test suite folder builds an independent
// binary). Static unless a test explicitly advances it. ----
static uint32_t g_fakeMillis = 0;
uint32_t millis() { return g_fakeMillis; }
static void advanceMillis(uint32_t ms) { g_fakeMillis += ms; }
static void resetFakeClock() { g_fakeMillis = 0; }

// Test-only transport that always reports "no frame available" but
// advances the fake clock a bit on every poll -- lets a genuinely
// blocking loop (like requestVIN()) reach its timeout deterministically
// without an infinite loop, without making the shared fake millis()
// auto-tick for every other test in this binary.
class TimeAdvancingEmptyTransport : public OBDTransport {
public:
    bool begin() override { return true; }
    bool sendFrame(const CANFrame&) override { return true; }
    bool receiveFrame(CANFrame&) override {
        advanceMillis(50);
        return false;
    }
    bool available() override { return false; }
};

static MockTransport* transport = nullptr;
static OBD2* obd2 = nullptr;

void setUp(void) {
    resetFakeClock();
    transport = new MockTransport();
    obd2 = new OBD2(*transport);
    obd2->begin();
}

void tearDown(void) {
    delete obd2;
    delete transport;
    obd2 = nullptr;
    transport = nullptr;
}

static CANFrame makeFrame(uint32_t id, std::initializer_list<uint8_t> bytes) {
    CANFrame f;
    f.id = id;
    f.dlc = 8;
    uint8_t i = 0;
    for (uint8_t b : bytes) {
        if (i >= 8) break;
        f.data[i++] = b;
    }
    return f;
}

// ---- Tests ----

void test_full_multiframe_vin_reassembles_correctly(void) {
    // Target VIN: "1HGCM82633A004352" (17 chars). Payload = mode(0x49) +
    // pid(0x02) + NODI(0x01) + 17 VIN bytes = 20 bytes total, which
    // splits exactly into FF(6) + CF(7) + CF(7) with no padding needed.
    const char* vin = "1HGCM82633A004352";
    TEST_ASSERT_EQUAL(17, strlen(vin));

    // FF: length=20 (0x0014), payload[0..3] = mode, pid, NODI, VIN[0..2]
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x10, 0x14, 0x49, 0x02, 0x01, '1', 'H', 'G'}));
    // CF SN=1: VIN[3..9]
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x21, 'C', 'M', '8', '2', '6', '3', '3'}));
    // CF SN=2: VIN[10..16]
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x22, 'A', '0', '0', '4', '3', '5', '2'}));

    char outVin[18] = {0};
    TEST_ASSERT_TRUE(obd2->requestVIN(outVin, sizeof(outVin), 1000));
    TEST_ASSERT_EQUAL_STRING(vin, outVin);

    // Confirm a Flow Control frame was sent back to the responding ECU
    // (0x7E0 = 0x7E8 - 0x8) after the First Frame, in addition to the
    // initial request.
    const auto& sent = transport->sentFrames();
    TEST_ASSERT_EQUAL(2, sent.size());
    TEST_ASSERT_EQUAL_HEX32(0x7E0, sent[1].id);
    TEST_ASSERT_EQUAL_HEX8((ISOTP_TYPE_FC << 4) | ISOTP_FC_CONTINUE_TO_SEND, sent[1].data[0]);
}

void test_short_vin_as_single_frame_still_works(void) {
    // Not the expected case for a real 17-char VIN, but the code path
    // exists (some short/malformed response), so verify it doesn't
    // require a First Frame to have arrived first.
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x06, 0x49, 0x02, 0x01, 'A', 'B', 'C'}));

    char outVin[18] = {0};
    TEST_ASSERT_TRUE(obd2->requestVIN(outVin, sizeof(outVin), 1000));
    TEST_ASSERT_EQUAL_STRING("ABC", outVin);
}

void test_oversized_first_frame_length_is_rejected(void) {
    // Announced length (200) exceeds MAX_ISOTP_PAYLOAD -- must fail
    // cleanly rather than overflow the reassembly buffer.
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x10, 200, 0x49, 0x02, 0x01, 'X', 'X', 'X'}));

    char outVin[18] = {0};
    TEST_ASSERT_FALSE(obd2->requestVIN(outVin, sizeof(outVin), 1000));
}

void test_out_of_sequence_consecutive_frame_is_rejected(void) {
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x10, 0x14, 0x49, 0x02, 0x01, '1', 'H', 'G'}));
    // Should be SN=1, but arrives as SN=2 -- simulates a dropped/reordered frame.
    transport->enqueueRxFrame(makeFrame(0x7E8, {0x22, 'C', 'M', '8', '2', '6', '3', '3'}));

    char outVin[18] = {0};
    TEST_ASSERT_FALSE(obd2->requestVIN(outVin, sizeof(outVin), 1000));
}

void test_no_response_times_out(void) {
    TimeAdvancingEmptyTransport emptyTransport;
    OBD2 lonelyObd2(emptyTransport);
    lonelyObd2.begin();

    char outVin[18] = {0};
    TEST_ASSERT_FALSE(lonelyObd2.requestVIN(outVin, sizeof(outVin), 200));
}

void test_rejects_buffer_too_small_for_vin(void) {
    char tooSmall[10]; // VIN needs 18 (17 chars + null)
    TEST_ASSERT_FALSE(obd2->requestVIN(tooSmall, sizeof(tooSmall), 1000));
    // Should fail before even sending a request.
    TEST_ASSERT_EQUAL(0, transport->sentFrames().size());
}

// ---- Runner ----
int main(int /*argc*/, char** /*argv*/) {
    UNITY_BEGIN();
    RUN_TEST(test_full_multiframe_vin_reassembles_correctly);
    RUN_TEST(test_short_vin_as_single_frame_still_works);
    RUN_TEST(test_oversized_first_frame_length_is_rejected);
    RUN_TEST(test_out_of_sequence_consecutive_frame_is_rejected);
    RUN_TEST(test_no_response_times_out);
    RUN_TEST(test_rejects_buffer_too_small_for_vin);
    return UNITY_END();
}