#include <unity.h>
#include "OBD2.h"
#include "OBDPids.h"
#include "transports/MockTransport.h"

using namespace obd;

// ---- Fake clock (see test_obd2_parsing.cpp for rationale) ----
static uint32_t g_fakeMillis = 0;
uint32_t millis() { return g_fakeMillis; }
static void advanceMillis(uint32_t ms) { g_fakeMillis += ms; }
static void resetFakeClock() { g_fakeMillis = 0; }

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

// Builds a supported-PIDs response for range [rangeStartPid+1 .. +32].
static CANFrame makeSupportResponse(uint8_t rangeStartPid, uint32_t bitmask) {
    CANFrame f;
    f.id = 0x7E8;
    f.dlc = 8;
    f.data[0] = 0x06; // SF, mode+pid+4 bytes
    f.data[1] = MODE_CURRENT_DATA | 0x40;
    f.data[2] = rangeStartPid;
    f.data[3] = static_cast<uint8_t>((bitmask >> 24) & 0xFF);
    f.data[4] = static_cast<uint8_t>((bitmask >> 16) & 0xFF);
    f.data[5] = static_cast<uint8_t>((bitmask >> 8) & 0xFF);
    f.data[6] = static_cast<uint8_t>(bitmask & 0xFF);
    f.data[7] = 0x00;
    return f;
}

// ---- Tests ----

void test_query_supported_pids_decodes_bitmask(void) {
    // A = 0x98 (PIDs 1,4,5 supported), B = 0x18 (PIDs 12,13 supported),
    // C = 0x80 (PID 17 supported), D = 0x00 (PIDs 25-32 unsupported).
    const uint32_t bitmask = 0x98188000;
    transport->enqueueRxFrame(makeSupportResponse(PID_SUPPORTED_01_20, bitmask));

    uint32_t result = 0;
    TEST_ASSERT_TRUE(obd2->querySupportedPIDs(PID_SUPPORTED_01_20, result, 1000));
    TEST_ASSERT_EQUAL_HEX32(bitmask, result);
}

void test_is_pid_supported_matches_expected_bits(void) {
    const uint32_t bitmask = 0x98188000;

    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x01));
    TEST_ASSERT_FALSE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x02));
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, PID_ENGINE_LOAD));  // 0x04
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, PID_COOLANT_TEMP)); // 0x05
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, PID_RPM));          // 0x0C
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, PID_SPEED));        // 0x0D
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, PID_THROTTLE));     // 0x11
    TEST_ASSERT_FALSE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x20)); // last bit, unset in this example
}

void test_is_pid_supported_rejects_out_of_range(void) {
    const uint32_t bitmask = 0xFFFFFFFF; // everything "supported" -- range check should still reject
    TEST_ASSERT_FALSE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x00)); // == rangeStartPid itself
    TEST_ASSERT_FALSE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x21)); // one past the range
    TEST_ASSERT_TRUE(OBD2::isPidSupported(PID_SUPPORTED_01_20, bitmask, 0x20));  // last valid PID in range
}

void test_wrong_range_response_is_ignored_then_correct_one_matches(void) {
    // Stray response for a different range query, followed by the
    // actual one we're waiting for.
    transport->enqueueRxFrame(makeSupportResponse(PID_SUPPORTED_21_40, 0xAAAAAAAA));
    transport->enqueueRxFrame(makeSupportResponse(PID_SUPPORTED_01_20, 0x12345678));

    uint32_t result = 0;
    TEST_ASSERT_TRUE(obd2->querySupportedPIDs(PID_SUPPORTED_01_20, result, 1000));
    TEST_ASSERT_EQUAL_HEX32(0x12345678, result);
}

void test_no_response_times_out(void) {
    TimeAdvancingEmptyTransport emptyTransport;
    OBD2 lonelyObd2(emptyTransport);
    lonelyObd2.begin();

    uint32_t result = 0;
    TEST_ASSERT_FALSE(lonelyObd2.querySupportedPIDs(PID_SUPPORTED_01_20, result, 200));
}

void test_check_core_pid_support_all_supported(void) {
    // A=0x98 (PIDs 1,4,5), B=0x18 (PIDs 12,13), C=0x80 (PID 17) --
    // exactly the 5 CORE_PIDS entries (0x04,0x05,0x0C,0x0D,0x11), plus
    // PID 1 which isn't checked since it's not in CORE_PIDS.
    transport->enqueueRxFrame(makeSupportResponse(PID_SUPPORTED_01_20, 0x98188000));

    uint8_t unsupportedMask = 0xFF; // deliberately non-zero to prove it gets cleared
    TEST_ASSERT_TRUE(obd2->checkCorePIDSupport(unsupportedMask, 1000));
    TEST_ASSERT_EQUAL_HEX8(0x00, unsupportedMask);
}

void test_check_core_pid_support_some_missing(void) {
    // Same as above but with coolant temp (0x05, index 1) and throttle
    // (0x11, index 4) support bits cleared -- simulates a vehicle that
    // doesn't expose those two.
    transport->enqueueRxFrame(makeSupportResponse(PID_SUPPORTED_01_20, 0x90180000));

    uint8_t unsupportedMask = 0;
    TEST_ASSERT_TRUE(obd2->checkCorePIDSupport(unsupportedMask, 1000));
    const uint8_t expected = (1u << 1) | (1u << 4); // CORE_PIDS[1]=coolant, CORE_PIDS[4]=throttle
    TEST_ASSERT_EQUAL_HEX8(expected, unsupportedMask);
}

void test_check_core_pid_support_propagates_query_failure(void) {
    TimeAdvancingEmptyTransport emptyTransport;
    OBD2 lonelyObd2(emptyTransport);
    lonelyObd2.begin();

    uint8_t unsupportedMask = 0;
    TEST_ASSERT_FALSE(lonelyObd2.checkCorePIDSupport(unsupportedMask, 200));
}

// ---- Runner ----
int main(int /*argc*/, char** /*argv*/) {
    UNITY_BEGIN();
    RUN_TEST(test_query_supported_pids_decodes_bitmask);
    RUN_TEST(test_is_pid_supported_matches_expected_bits);
    RUN_TEST(test_is_pid_supported_rejects_out_of_range);
    RUN_TEST(test_wrong_range_response_is_ignored_then_correct_one_matches);
    RUN_TEST(test_no_response_times_out);
    RUN_TEST(test_check_core_pid_support_all_supported);
    RUN_TEST(test_check_core_pid_support_some_missing);
    RUN_TEST(test_check_core_pid_support_propagates_query_failure);
    return UNITY_END();
}