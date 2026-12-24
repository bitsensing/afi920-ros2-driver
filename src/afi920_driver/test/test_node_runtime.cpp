// Copyright (c) 2026 bitsensing Inc. All rights reserved.
// Runtime behavior that needs no sensor: parameter changes, TCP reconnect and
// PMOI reception. Everything here talks to 127.0.0.1 only.
#include <gtest/gtest.h>

#include "afi920_driver/afi920_node.hpp"
#include "afi920_driver/someip/e2e.hpp"
#include "afi920_driver/transport/tcp_stream_client.hpp"

#include <afi920_msgs/msg/moving_object_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using afi920_driver::Afi920Node;
using afi920_driver::TcpStreamClient;
using std::chrono::milliseconds;
using std::chrono::steady_clock;

// A test that cannot run is reported as skipped. GTEST_SKIP needs gtest 1.10 and
// Foxy builds against gtest 1.8, where the reason is recorded as the "skipped"
// property of the test in the result XML.
#ifdef GTEST_SKIP
#define AFI920_SKIP_TEST(reason) GTEST_SKIP() << (reason)
#else
#define AFI920_SKIP_TEST(reason)                             \
    do {                                                     \
        ::testing::Test::RecordProperty("skipped", (reason)); \
        std::cout << (reason) << std::endl;                  \
        return;                                              \
    } while (0)
#endif

namespace {

// Loopback listener on a free port (port 0) or a given port. Listen() can be
// called after construction so a client sees the port refused first.
class LoopbackListener {
public:
    explicit LoopbackListener(uint16_t port = 0)
    {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        bound_ = ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
        socklen_t len = sizeof(addr);
        ::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len);
        port_ = ntohs(addr.sin_port);
    }
    ~LoopbackListener()
    {
        ClosePeer();
        if (fd_ >= 0) ::close(fd_);
    }
    bool bound() const { return bound_; }
    uint16_t port() const { return port_; }
    void Listen() { ::listen(fd_, 1); }
    bool Accept()
    {
        peer_ = ::accept(fd_, nullptr, nullptr);
        return peer_ >= 0;
    }
    /// Accept one connection if a client connects within timeout_ms.
    bool AcceptWithin(int timeout_ms)
    {
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        if (::poll(&pfd, 1, timeout_ms) <= 0) return false;
        return Accept();
    }
    void Send(const std::vector<uint8_t>& bytes)
    {
        ::send(peer_, bytes.data(), bytes.size(), MSG_NOSIGNAL);
    }
    void ClosePeer()
    {
        if (peer_ >= 0) ::close(peer_);
        peer_ = -1;
    }

private:
    int fd_ = -1;
    int peer_ = -1;
    uint16_t port_ = 0;
    bool bound_ = false;
};

// SOME/IP-like frame: MessageID (4) + Length (4) + Length bytes.
std::vector<uint8_t> Frame(uint32_t length)
{
    std::vector<uint8_t> f(8 + length, 0x5A);
    f[4] = static_cast<uint8_t>(length >> 24);
    f[5] = static_cast<uint8_t>(length >> 16);
    f[6] = static_cast<uint8_t>(length >> 8);
    f[7] = static_cast<uint8_t>(length);
    return f;
}

void PutLe32(std::vector<uint8_t>& buf, size_t offset, uint32_t value)
{
    for (size_t i = 0; i < 4; ++i) buf[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

// PMOI message as the sensor sends it on TCP 30512: SOME/IP (16) + E2E (20)
// + ISO23150 Header (24) + PMOI list header (6) + objects (116 each).
// Object i carries object_id i + 1 and position_x 10 + i.
std::vector<uint8_t> PmoiMessage(uint32_t e2e_counter, uint32_t message_counter,
                                 uint8_t data_qualifier, uint16_t num_objects,
                                 uint16_t session_id)
{
    std::vector<uint8_t> body(30 + 116 * static_cast<size_t>(num_objects), 0);
    body[0] = 1;     // InterfaceVersionID 1.3.0
    body[1] = 3;
    body[3] = 0x02;  // IID_PotentiallyMovingObjects
    body[4] = 1;
    body[5] = 1;
    PutLe32(body, 6, 123456789u);  // Timestamp (low 32 bits)
    PutLe32(body, 14, message_counter);
    PutLe32(body, 18, 100000000u);
    body[23] = data_qualifier;
    body[25] = 30;   // RecognisedPMOCapability
    body[28] = static_cast<uint8_t>(num_objects);
    for (uint16_t i = 0; i < num_objects; ++i) {
        const size_t base = 30 + 116 * static_cast<size_t>(i);
        const float existence = 100.0f;
        const float position_x = 10.0f + static_cast<float>(i);
        std::memcpy(&body[base + 0], &existence, 4);
        body[base + 4] = static_cast<uint8_t>(i + 1);
        std::memcpy(&body[base + 23], &position_x, 4);
        body[base + 111] = 2;  // stationary
    }

    std::vector<uint8_t> msg(16 + 20 + body.size(), 0);
    const uint32_t length = static_cast<uint32_t>(8 + 20 + body.size());
    msg[0] = 0x60;   // Message ID 0x60008005
    msg[2] = 0x80;
    msg[3] = 0x05;
    msg[4] = static_cast<uint8_t>(length >> 24);
    msg[5] = static_cast<uint8_t>(length >> 16);
    msg[6] = static_cast<uint8_t>(length >> 8);
    msg[7] = static_cast<uint8_t>(length);
    msg[9] = 0x01;   // Client ID 0x0001
    msg[10] = static_cast<uint8_t>(session_id >> 8);
    msg[11] = static_cast<uint8_t>(session_id);
    msg[12] = 0x01;  // Protocol Version
    msg[13] = 0x01;  // Interface Version
    msg[14] = 0x02;  // NOTIFICATION
    afi920_driver::e2e_build_header(msg.data() + 16, afi920_driver::kE2eDataIdPmoi,
                                    e2e_counter, body.data(), body.size());
    std::memcpy(msg.data() + 36, body.data(), body.size());
    return msg;
}

}  // namespace

TEST(TcpStreamClientRuntime, FirstConnectFailureIsRetriedUntilTheServerAppears)
{
    LoopbackListener server;  // bound, not listening: connects are refused
    TcpStreamClient client("127.0.0.1", server.port(), 4096, 500, 20);
    ASSERT_LT(client.Connect(), 0);
    EXPECT_FALSE(client.IsOpen());

    std::vector<uint8_t> buf(4096);
    // First retry after 1 s fails and doubles the backoff.
    EXPECT_LT(client.Receive(buf.data(), buf.size()), 0);
    EXPECT_EQ(client.NextReconnectDelayMs(), 2000);

    server.Listen();
    std::thread accept_thread([&server] { server.Accept(); });
    EXPECT_EQ(client.Receive(buf.data(), buf.size()), 0);  // reconnected
    accept_thread.join();
    EXPECT_TRUE(client.IsOpen());
    EXPECT_EQ(client.NextReconnectDelayMs(), 1000);

    server.Send(Frame(4));
    int n = 0;
    for (int i = 0; i < 50 && n == 0; ++i) n = client.Receive(buf.data(), buf.size());
    EXPECT_EQ(n, 12);
}

TEST(TcpStreamClientRuntime, CloseInterruptsTheBackoffWait)
{
    LoopbackListener server;
    TcpStreamClient client("127.0.0.1", server.port(), 4096, 500, 20);
    ASSERT_LT(client.Connect(), 0);

    std::atomic<bool> returned{false};
    std::thread rx([&] {
        std::vector<uint8_t> buf(4096);
        client.Receive(buf.data(), buf.size());  // sleeps the 1 s backoff
        returned = true;
    });
    std::this_thread::sleep_for(milliseconds(100));
    const auto t0 = steady_clock::now();
    client.Close();
    rx.join();
    const auto waited = std::chrono::duration_cast<milliseconds>(steady_clock::now() - t0);
    EXPECT_TRUE(returned);
    EXPECT_LT(waited.count(), 500);
}

class NodeParameterTest : public ::testing::Test {
protected:
    // Per-test hooks: SetUpTestSuite() needs gtest 1.10, and Foxy builds against gtest 1.8.
    void SetUp() override
    {
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
    }
    void TearDown() override
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

TEST_F(NodeParameterTest, OnlyDynamicParametersChangeAtRuntime)
{
    // Loopback sensor: Config API and streams are refused and never leave the host.
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("sensor_ip", "127.0.0.1"),
        rclcpp::Parameter("host_ip", "127.0.0.1"),
        rclcpp::Parameter("min_range", 2.5),
    });
    auto node = std::make_shared<Afi920Node>(options);
    EXPECT_DOUBLE_EQ(node->get_parameter("min_range").as_double(), 2.5);

    auto ok = node->set_parameter(rclcpp::Parameter("min_range", 1.0));
    EXPECT_TRUE(ok.successful);
    EXPECT_DOUBLE_EQ(node->get_parameter("min_range").as_double(), 1.0);

    auto rejected = node->set_parameter(rclcpp::Parameter("sensor_ip", "127.0.0.2"));
    EXPECT_FALSE(rejected.successful);
    EXPECT_NE(rejected.reason.find("sensor_ip cannot be changed at runtime"), std::string::npos);
    EXPECT_EQ(node->get_parameter("sensor_ip").as_string(), "127.0.0.1");

    // A request mixing both kinds is rejected as a whole.
    auto mixed = node->set_parameters_atomically({
        rclcpp::Parameter("max_range", 50.0),
        rclcpp::Parameter("transport_mode", "udp"),
    });
    EXPECT_FALSE(mixed.successful);
    EXPECT_DOUBLE_EQ(node->get_parameter("max_range").as_double(), 300.0);

    const auto t0 = steady_clock::now();
    node.reset();
    const auto waited = std::chrono::duration_cast<milliseconds>(steady_clock::now() - t0);
    EXPECT_LT(waited.count(), 1000);  // retry threads stop promptly
}

using NodePmoiTest = NodeParameterTest;

TEST_F(NodePmoiTest, PmoiMessagesArePublishedAndTheConnectionIsReestablished)
{
    using afi920_msgs::msg::MovingObjectArray;

    // The driver connects to the fixed PMOI port 30512 of the sensor.
    LoopbackListener sensor(30512);
    if (!sensor.bound()) {
        AFI920_SKIP_TEST("127.0.0.1:30512 is in use; PMOI loopback test not run");
    }
    sensor.Listen();

    // UDP for RDI/SHI/SPI: PMOI stays TCP. An empty host_ip skips the Config API.
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("sensor_ip", "127.0.0.1"),
        rclcpp::Parameter("host_ip", ""),
        rclcpp::Parameter("transport_mode", "udp"),
        rclcpp::Parameter("parent_frame_id", "vehicle"),
        rclcpp::Parameter("publish_health", false),
        rclcpp::Parameter("publish_performance", false),
        rclcpp::Parameter("publish_objects", true),
    });
    auto node = std::make_shared<Afi920Node>(options);
    ASSERT_TRUE(sensor.AcceptWithin(5000));

    std::mutex mutex;
    std::vector<MovingObjectArray> received;
    auto listener = rclcpp::Node::make_shared("pmoi_listener");
    auto sub = listener->create_subscription<MovingObjectArray>(
        "PMOI", rclcpp::SensorDataQoS(),
        [&](MovingObjectArray::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex);
            received.push_back(*msg);
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(listener);

    auto count = [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return received.size();
    };
    auto spin_until = [&](size_t n, int timeout_ms) {
        const auto deadline = steady_clock::now() + milliseconds(timeout_ms);
        while (count() < n && steady_clock::now() < deadline) {
            executor.spin_some(milliseconds(10));
            std::this_thread::sleep_for(milliseconds(10));
        }
        return count() >= n;
    };

    // Warm-up: DataQualifier 1 without objects every 100 ms until the
    // subscription is matched and one message arrives.
    uint32_t e2e_counter = 1;
    uint16_t session = 1;
    bool matched = false;
    for (int i = 0; i < 50 && !matched; ++i) {
        sensor.Send(PmoiMessage(e2e_counter++, 0, 1, 0, session++));
        matched = spin_until(1, 100);
    }
    ASSERT_TRUE(matched);
    spin_until(SIZE_MAX, 200);  // let any later warm-up message arrive before clearing
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto& first = received.front();
        EXPECT_EQ(first.header.frame_id, "vehicle");
        EXPECT_EQ(first.data_qualifier, 1);
        EXPECT_TRUE(first.objects.empty());
        EXPECT_EQ(first.max_objects, 30);
        received.clear();
    }

    // New tracker output, then one cycle without PMOI, then a resend (DataQualifier 6).
    const uint32_t base = e2e_counter + 10;
    sensor.Send(PmoiMessage(base, 57, 0, 2, session++));
    sensor.Send(PmoiMessage(base + 2, 57, 6, 2, session++));
    std::vector<uint8_t> corrupted = PmoiMessage(base + 3, 58, 0, 1, session++);
    corrupted.back() ^= 0xFF;  // body no longer matches the CRC
    sensor.Send(corrupted);
    ASSERT_TRUE(spin_until(3, 3000));
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto& fresh = received[0];
        EXPECT_EQ(fresh.e2e_counter, base);
        EXPECT_EQ(fresh.message_counter, 57u);
        EXPECT_EQ(fresh.data_qualifier, 0);
        EXPECT_EQ(fresh.e2e_result, 0);
        EXPECT_TRUE(fresh.e2e_length_ok);
        EXPECT_TRUE(fresh.e2e_data_id_ok);
        EXPECT_EQ(fresh.timestamp_measurement_ns, 123456789u);
        ASSERT_EQ(fresh.objects.size(), 2u);
        EXPECT_EQ(fresh.objects[0].object_id, 1);
        EXPECT_EQ(fresh.objects[1].object_id, 2);
        EXPECT_FLOAT_EQ(fresh.objects[1].position_x, 11.0f);
        EXPECT_FLOAT_EQ(fresh.objects[1].existence_probability, 100.0f);
        EXPECT_EQ(fresh.objects[1].movement_status, 2);

        const auto& resend = received[1];
        EXPECT_EQ(resend.data_qualifier, 6);
        EXPECT_EQ(resend.message_counter, 57u);
        EXPECT_EQ(resend.missing_before, 1u);
        EXPECT_FALSE(resend.sensor_restarted);
        EXPECT_EQ(resend.objects.size(), 2u);

        const auto& bad_crc = received[2];
        EXPECT_EQ(bad_crc.e2e_result, 1);  // RESULT_CRC_MISMATCH, still published
        EXPECT_EQ(bad_crc.message_counter, 58u);
        received.clear();
    }

    // Connection loss: the driver reconnects after its 1 s backoff.
    sensor.ClosePeer();
    ASSERT_TRUE(sensor.AcceptWithin(5000));
    sensor.Send(PmoiMessage(base + 20, 70, 0, 1, session++));
    ASSERT_TRUE(spin_until(1, 3000));
    {
        std::lock_guard<std::mutex> lock(mutex);
        EXPECT_EQ(received[0].message_counter, 70u);
        EXPECT_EQ(received[0].missing_before, 16u);
    }

    executor.remove_node(listener);
    const auto t0 = steady_clock::now();
    node.reset();
    const auto waited = std::chrono::duration_cast<milliseconds>(steady_clock::now() - t0);
    EXPECT_LT(waited.count(), 1000);
}

TEST_F(NodePmoiTest, PmoiIsOnByDefault)
{
    LoopbackListener sensor(30512);
    if (!sensor.bound()) {
        AFI920_SKIP_TEST("127.0.0.1:30512 is in use; PMOI loopback test not run");
    }
    sensor.Listen();

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("sensor_ip", "127.0.0.1"),
        rclcpp::Parameter("host_ip", ""),
        rclcpp::Parameter("transport_mode", "udp"),
    });
    auto node = std::make_shared<Afi920Node>(options);
    EXPECT_TRUE(node->get_parameter("publish_objects").as_bool());
    EXPECT_TRUE(sensor.AcceptWithin(1500));  // connects to 30512 without any parameter
    EXPECT_EQ(node->count_publishers("/PMOI"), 1u);
}

TEST_F(NodePmoiTest, PmoiConnectDoesNotHoldTheConstructorOrTheDestructor)
{
    // Nothing is expected to listen on 30512. The first PMOI connect runs in the
    // PMOI thread, so the constructor returns without waiting for it, and the
    // destructor interrupts the connect or the backoff wait that follows it.
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("sensor_ip", "127.0.0.1"),
        rclcpp::Parameter("host_ip", ""),
        rclcpp::Parameter("transport_mode", "udp"),
        rclcpp::Parameter("publish_health", false),
        rclcpp::Parameter("publish_performance", false),
        rclcpp::Parameter("publish_objects", true),
    });
    // The first node of a context creates the DDS participant, which can take
    // seconds; create it first so the timing covers the Afi920Node constructor.
    auto warmup = rclcpp::Node::make_shared("pmoi_warmup");
    const auto t0 = steady_clock::now();
    auto node = std::make_shared<Afi920Node>(options);
    const auto constructed = std::chrono::duration_cast<milliseconds>(steady_clock::now() - t0);
    RecordProperty("constructor_ms", static_cast<int>(constructed.count()));
    EXPECT_LT(constructed.count(), 4000);  // below the 5 s connect timeout of TcpStreamClient

    std::this_thread::sleep_for(milliseconds(300));  // the PMOI thread is connecting or waiting
    const auto t1 = steady_clock::now();
    node.reset();
    const auto destroyed = std::chrono::duration_cast<milliseconds>(steady_clock::now() - t1);
    EXPECT_LT(destroyed.count(), 1000);
}
