#include <unity.h>
#include "OBD2.h"
#include "OBDPids.h"
#include "transports/MockTransport.h"

using namespace obd;

// ---- Fake clock ----
// Defines the `millis()` that OBD2.cpp declares `extern` under the
// non-Arduino (native/test) build path. Deliberately test-controlled
// rather than backed by real wall-clock time -- the timeout test below
// needs to jump forward in time instantly rather than actually sleep,
// and every other test needs elapsed time to stay at exactly 0 unless
// a test advances it on purpose.
static uint32_t g_fakeMillis = 0;
uint32_t millis() { return g_fakeMillis; }
static void advanceMillis(uint32_t ms) { g_fakeMillis += ms; }
static void resetFakeClock() { g_fakeMillis = 0; }

// ---- Test fixtures ----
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

// Builds a valid single-frame positive response.
// mode/pid echo the request; dataBytes are the A/B/.. payload.
static CANFrame makeSingleFrameResponse(uint8_t mode, uint8_t pid,
                                         const uint8_t* dataBytes, uint8_t dataLen) {
    CANFrame f;
    f.id = 0x7E8; // ECU 0 response
    f.dlc = 8;
    f.data[0] = static_cast<uint8_t>(0x02 + dataLen); // PCI: SF, len = mode+pid+data
    f.data[1] = static_cast<uint8_t>(mode | 0x40);     // positive response
    f.data[2] = pid;
    for (uint8_t i = 0; i < dataLen && i < 5; ++i) {
        f.data[3 + i] = dataBytes[i];
    }
    return f;
}

// ---- Tests ----

void test_request_pid_sends_correctly_framed_request(void) {
    TEST_ASSERT_TRUE(obd2->requestPID(PID_RPM));
    TEST_ASSERT_EQUAL(QueryState::WAITING, obd2->state());

    const auto& sent = transport->sentFrames();
    TEST_ASSERT_EQUAL(1, sent.size());
    TEST_ASSERT_EQUAL_HEX32(OBD_FUNCTIONAL_REQUEST_ID, sent[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x02, sent[0].data[0]); // SF, 2 payload bytes
    TEST_ASSERT_EQUAL_HEX8(MODE_CURRENT_DATA, sent[0].data[1]);
    TEST_ASSERT_EQUAL_HEX8(PID_RPM, sent[0].data[2]);
}

void test_valid_single_frame_response_decodes(void) {
    obd2->requestPID(PID_RPM);

    // A=0x0F(15), B=0xA0(160) -> ((15*256)+160)/4 = 1000 rpm
    uint8_t rpmBytes[2] = {0x0F, 0xA0};
    transport->enqueueRxFrame(makeSingleFrameResponse(MODE_CURRENT_DATA, PID_RPM, rpmBytes, 2));

    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::READY, obd2->state());

    float value = 0.0f;
    TEST_ASSERT_TRUE(obd2->getResult(value));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000.0f, value);
    TEST_ASSERT_EQUAL(QueryState::IDLE, obd2->state());
}

void test_negative_response_is_ignored(void) {
    obd2->requestPID(PID_COOLANT_TEMP);

    // 0x7F = negative response; byte 2 = requested mode; byte 3 = NRC.
    CANFrame negResp;
    negResp.id = 0x7E8;
    negResp.dlc = 8;
    negResp.data[0] = 0x03; // SF, 3 payload bytes
    negResp.data[1] = 0x7F;
    negResp.data[2] = MODE_CURRENT_DATA;
    negResp.data[3] = 0x11; // NRC: service not supported
    transport->enqueueRxFrame(negResp);

    obd2->update();
    // Should NOT resolve -- negative response isn't a valid answer.
    TEST_ASSERT_EQUAL(QueryState::WAITING, obd2->state());

    advanceMillis(1500); // past default 1000ms timeout
    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::TIMED_OUT, obd2->state());
}

void test_wrong_pid_response_is_skipped_then_correct_one_matches(void) {
    obd2->requestPID(PID_SPEED);

    // Stray response for a different PID (e.g. left over from other
    // traffic on the bus), followed by the actual correct response --
    // both queued before update() runs, to prove the drain loop in
    // OBD2::update() keeps reading past a non-match instead of stopping.
    uint8_t rpmBytes[2] = {0x00, 0x00};
    transport->enqueueRxFrame(makeSingleFrameResponse(MODE_CURRENT_DATA, PID_RPM, rpmBytes, 2));

    uint8_t speedByte[1] = {80}; // 80 km/h
    transport->enqueueRxFrame(makeSingleFrameResponse(MODE_CURRENT_DATA, PID_SPEED, speedByte, 1));

    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::READY, obd2->state());

    float value = 0.0f;
    TEST_ASSERT_TRUE(obd2->getResult(value));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 80.0f, value);
}

void test_multiframe_pci_is_ignored(void) {
    obd2->requestPID(PID_ENGINE_LOAD);

    // A First Frame (ISO-TP PCI high nibble 0x1) that we don't handle
    // yet -- e.g. what a VIN response's start would look like arriving
    // while we're mid-poll for a core PID. Must be ignored, not
    // misparsed as a malformed single frame.
    CANFrame firstFrame;
    firstFrame.id = 0x7E8;
    firstFrame.dlc = 8;
    firstFrame.data[0] = 0x10; // FF PCI, high nibble 0x1
    firstFrame.data[1] = 0x14; // remaining length low byte (arbitrary here)
    transport->enqueueRxFrame(firstFrame);

    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::WAITING, obd2->state());

    // Correct response arrives afterward -- should still resolve fine.
    uint8_t loadByte[1] = {127}; // ~49.8%
    transport->enqueueRxFrame(makeSingleFrameResponse(MODE_CURRENT_DATA, PID_ENGINE_LOAD, loadByte, 1));
    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::READY, obd2->state());
}

void test_no_response_times_out(void) {
    obd2->requestPID(PID_THROTTLE);
    TEST_ASSERT_EQUAL(QueryState::WAITING, obd2->state());

    advanceMillis(999);
    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::WAITING, obd2->state()); // not yet

    advanceMillis(2);
    obd2->update();
    TEST_ASSERT_EQUAL(QueryState::TIMED_OUT, obd2->state());
}

void test_cannot_start_second_request_while_one_in_flight(void) {
    TEST_ASSERT_TRUE(obd2->requestPID(PID_RPM));
    TEST_ASSERT_FALSE(obd2->requestPID(PID_SPEED)); // rejected -- see OBD2.h note on queuing
    TEST_ASSERT_EQUAL(1, transport->sentFrames().size());
}

// ---- Runner ----
int main(int /*argc*/, char** /*argv*/) {
    UNITY_BEGIN();
    RUN_TEST(test_request_pid_sends_correctly_framed_request);
    RUN_TEST(test_valid_single_frame_response_decodes);
    RUN_TEST(test_negative_response_is_ignored);
    RUN_TEST(test_wrong_pid_response_is_skipped_then_correct_one_matches);
    RUN_TEST(test_multiframe_pci_is_ignored);
    RUN_TEST(test_no_response_times_out);
    RUN_TEST(test_cannot_start_second_request_while_one_in_flight);
    return UNITY_END();
}