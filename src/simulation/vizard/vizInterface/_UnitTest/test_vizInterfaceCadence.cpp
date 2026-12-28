/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

#include "simulation/vizard/vizInterface/vizInterface.h"
#include <google/protobuf/io/coded_stream.h>
#include <gtest/gtest.h>
#include <zmq.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <future>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

TEST(VizInterfaceMessages, FirstWriteAndRetainedFrame)
{
    Message<CameraConfigMsgPayload> camera;
    VizInterface viz;
    viz.addCamMsgToModule(&camera);
    auto& status = viz.cameraConfMsgStatus.at(0);
    viz.ReadBSKMessages();
    EXPECT_FALSE(status.hasRead);
    CameraConfigMsgPayload payload{};
    camera.write(&payload, 0, UINT64_MAX);
    viz.ReadBSKMessages();
    EXPECT_TRUE(status.dataFresh);
    viz.ReadBSKMessages();
    EXPECT_TRUE(status.dataFresh);
    status.dataFresh = false;
    viz.ReadBSKMessages();
    EXPECT_FALSE(status.dataFresh);
    camera.write(&payload, 0, 0);
    viz.ReadBSKMessages();
    EXPECT_TRUE(status.dataFresh);
}

constexpr uint64_t stepDuration = 1000000000; // [ns]
constexpr int lastStep = 21;
constexpr int64_t cameraId = 7;
const std::string imageRequest = "REQUEST_IMAGE_" + std::to_string(cameraId);
const std::string imageBytes("BSK\0", 4);
const std::string imageLength("\0\0\0\4", 4); // Network-order byte count.

/*! @brief Throw on a malformed request so a protocol failure cannot look like a successful exchange.
 *  @param condition Expected protocol condition.
 *  @param description Error reported if the condition is false.
 */
void require(bool condition, const char* description)
{
    if (!condition) {
        throw std::runtime_error(description);
    }
}

/*! @brief Substitute a reply on the specified request. An empty frame list disconnects the peer. */
struct ReplyFault
{
    std::string request;
    std::size_t occurrence;
    std::vector<std::string> frames;
};

/*! @brief Minimal Vizard peer; its socket is created, used, and destroyed on the worker thread.
 *  @note Read the captured exchanges only after stop() joins the worker. CTest's process timeout
 *        bounds failures that leave VizInterface waiting for a response.
 */
class MockVizard
{
  public:
    explicit MockVizard(ReplyFault fault = {})
        : fault(std::move(fault))
    {
        auto ready = this->addressPromise.get_future();
        this->worker = std::thread([this] { this->serve(); });
        try {
            this->address = ready.get();
        } catch (...) {
            this->worker.join();
            throw;
        }
    }

    ~MockVizard() { this->stop(); }

    void stop()
    {
        this->stopRequested = true;
        if (this->worker.joinable()) {
            this->worker.join();
        }
    }

    std::string address;
    std::string error;
    std::vector<std::string> requests;
    std::vector<std::string> scenes;
    std::vector<uint64_t> updateTimes;                       // [ns]
    std::vector<uint64_t> inputTimes;                        // [ns]
    std::vector<uint64_t> screenshotIntervals;               // [ns] Intervals sent for the configured camera.
    std::vector<std::pair<uint64_t, int64_t>> imageRequests; // [ns, camera ID]

  private:
    void serve()
    {
        bool ready = false;
        try {
            zmq::context_t context(1);
            zmq::socket_t socket(context, zmq::socket_type::rep);
            const int receiveTimeout = 10; // [ms] Poll for stop between requests.
            const int sendTimeout = 1000;  // [ms]
            const int linger = 0;          // [ms]
            socket.set(zmq::sockopt::rcvtimeo, receiveTimeout);
            socket.set(zmq::sockopt::sndtimeo, sendTimeout);
            socket.set(zmq::sockopt::linger, linger);
            socket.bind("tcp://127.0.0.1:*");
            this->addressPromise.set_value(socket.get(zmq::sockopt::last_endpoint));
            ready = true;

            uint64_t currentTime = 0; // [ns]
            std::size_t matchingRequests = 0;
            while (!this->stopRequested) {
                std::vector<std::string> frames;
                do {
                    zmq::message_t frame;
                    if (!socket.recv(frame)) {
                        require(frames.empty(), "Incomplete request from VizInterface");
                        break;
                    }
                    frames.push_back(frame.to_string());
                } while (socket.get(zmq::sockopt::rcvmore));
                if (frames.empty()) {
                    continue;
                }

                this->requests.push_back(frames[0]);
                std::vector<std::string> reply;
                if (frames[0] == "SIM_UPDATE") {
                    require(frames.size() == 4 && frames[1].empty() && frames[2].empty(), "Invalid SIM_UPDATE framing");
                    vizProtobufferMessage::VizMessage update;
                    require(update.ParseFromString(frames[3]), "Invalid SIM_UPDATE protobuf");
                    currentTime = static_cast<uint64_t>(update.currenttime().simtimeelapsed());
                    this->scenes.push_back(frames[3]);
                    this->updateTimes.push_back(currentTime);
                    for (const auto& camera : update.cameras()) {
                        if (camera.cameraid() == cameraId) {
                            this->screenshotIntervals.push_back(camera.renderrate());
                        }
                    }
                    reply = { "OK" };
                } else {
                    require(frames.size() == 1, "Unexpected multipart request");
                    if (frames[0] == "PING") {
                        reply = { "PONG" };
                    } else if (frames[0] == "REQUEST_INPUT") {
                        this->inputTimes.push_back(currentTime);
                        // An empty protobuf is a valid VizInput with no user events.
                        reply = { "VIZARD_INPUT", "" };
                    } else {
                        const std::string prefix = "REQUEST_IMAGE_";
                        require(frames[0].compare(0, prefix.size(), prefix) == 0, "Unknown VizInterface request");
                        const int64_t requestedId = std::stoll(frames[0].substr(prefix.size()));
                        this->imageRequests.emplace_back(currentTime, requestedId);
                        reply = { imageLength, imageBytes };
                    }
                }
                if (frames[0] == this->fault.request && ++matchingRequests == this->fault.occurrence) {
                    reply = this->fault.frames;
                    if (reply.empty()) {
                        return;
                    }
                }
                for (std::size_t i = 0; i < reply.size(); ++i) {
                    const auto flags = i + 1 < reply.size() ? zmq::send_flags::sndmore : zmq::send_flags::none;
                    require(socket.send(zmq::buffer(reply[i]), flags).has_value(), "Mock response timed out");
                }
            }
        } catch (const std::exception& exception) {
            if (!ready) {
                this->addressPromise.set_exception(std::current_exception());
            } else {
                this->error = exception.what();
                // Preserve the reason even if the module blocks until CTest terminates it.
                std::cerr << "Mock Vizard: " << this->error << std::endl;
            }
        }
    }

    const ReplyFault fault;
    std::atomic<bool> stopRequested{ false };
    std::promise<std::string> addressPromise;
    std::thread worker;
};

enum class CameraSetup
{
    Unwritten,
    ZeroOff,
    ZeroOn,
    Configured,
    Disabled,
    Delayed,
    MixedActiveFirst,
    MixedUnwrittenFirst,
    PauseResume
};

/*! @brief Check public input/output messages and wire requests in headless and live-stream modes. */
class VizInterfaceCadence : public testing::TestWithParam<bool>
{
  protected:
    /*! @brief Run past startup and compare against explicit expected image times, not a copy of the cadence predicate.
     *  @param setup Camera configuration, registration order, and publication schedule.
     *  @param imageSteps Simulation steps at which the configured camera should produce a new image.
     */
    void checkScenario(CameraSetup setup, const std::vector<int>& imageSteps)
    {
        MockVizard peer;
        Message<CameraConfigMsgPayload> camera;
        Message<CameraConfigMsgPayload> unwrittenCamera;
        VizInterface viz;
        const bool mixedCameras = setup == CameraSetup::MixedActiveFirst || setup == CameraSetup::MixedUnwrittenFirst;
        if (setup == CameraSetup::MixedUnwrittenFirst) {
            viz.addCamMsgToModule(&unwrittenCamera);
        }
        const std::size_t cameraIndex = viz.opnavImageOutMsgs.size();
        viz.addCamMsgToModule(&camera);
        if (setup == CameraSetup::MixedActiveFirst) {
            viz.addCamMsgToModule(&unwrittenCamera);
        }
        auto imageReader = viz.opnavImageOutMsgs[cameraIndex]->addSubscriber();

        CameraConfigMsgPayload payload = {};
        payload.cameraID = cameraId;
        payload.isOn = setup != CameraSetup::Disabled && setup != CameraSetup::ZeroOff;
        payload.renderRate = 3 * stepDuration; // [ns]
        payload.fieldOfView = 0.5;             // [rad]
        payload.resolution[0] = 8;
        payload.resolution[1] = 8;
        std::snprintf(payload.parentName, sizeof(payload.parentName), "%s", "spacecraft");
        if (setup == CameraSetup::ZeroOn || setup == CameraSetup::ZeroOff) {
            payload.renderRate = 0; // [ns]
        }
        if (setup != CameraSetup::Unwritten && setup != CameraSetup::Delayed) {
            camera.write(&payload, 0, 0);
        }

        const bool liveStream = GetParam();
        viz.liveStream = liveStream;
        viz.noDisplay = !liveStream;
        // Exercise the default and the screenshot opt-in in both streaming modes.
        if (mixedCameras) {
            viz.saveCameraImagesInVizard = true;
        }
        viz.reqComAddress = "127.0.0.1";
        viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
        viz.Reset(0);
        if (setup == CameraSetup::Configured) {
            viz.setCommunicationDeadline(5000); // [ms] Exercise bounded transfers in both streaming modes.
        }

        uint64_t lastImageTime = 0; // [ns]
        for (int step = 0; step <= lastStep; ++step) {
            SCOPED_TRACE(step);
            const uint64_t currentTime = static_cast<uint64_t>(step) * stepDuration; // [ns]
            if (setup == CameraSetup::PauseResume && step == 8) {
                payload.renderRate = 0; // [ns]
                camera.write(&payload, 0, currentTime);
            }
            // Publish after the 11 startup updates, at a time between image deadlines.
            if ((setup == CameraSetup::Delayed || setup == CameraSetup::PauseResume) && step == 14) {
                payload.renderRate = 3 * stepDuration; // [ns]
                camera.write(&payload, 0, currentTime);
            }
            viz.UpdateState(currentTime);

            if (std::find(imageSteps.begin(), imageSteps.end(), step) != imageSteps.end()) {
                lastImageTime = currentTime;
            }
            ASSERT_EQ(imageReader.isWritten(), lastImageTime != 0);
            if (lastImageTime != 0) {
                const auto image = imageReader();
                EXPECT_EQ(imageReader.timeWritten(), lastImageTime);
                EXPECT_EQ(image.timeTag, lastImageTime);
                EXPECT_EQ(image.cameraID, cameraId);
                EXPECT_EQ(image.valid, 1);
                ASSERT_EQ(image.imageBufferLength, static_cast<int>(imageBytes.size()));
                ASSERT_NE(image.imagePointer, nullptr);
                EXPECT_EQ(std::memcmp(image.imagePointer, imageBytes.data(), imageBytes.size()), 0);
            }
            if (mixedCameras) {
                const std::size_t unwrittenCameraIndex = cameraIndex == 0 ? 1 : 0;
                EXPECT_FALSE(viz.opnavImageOutMsgs[unwrittenCameraIndex]->addSubscriber().isWritten());
            }
        }

        peer.stop();
        EXPECT_TRUE(peer.error.empty()) << peer.error;
        std::vector<std::pair<uint64_t, int64_t>> expectedImages;
        for (const int step : imageSteps) {
            expectedImages.emplace_back(static_cast<uint64_t>(step) * stepDuration, cameraId);
        }
        EXPECT_EQ(peer.imageRequests, expectedImages);
        if (setup == CameraSetup::Configured || mixedCameras) {
            const uint64_t expectedInterval = mixedCameras ? payload.renderRate : 0; // [ns]
            EXPECT_EQ(peer.screenshotIntervals, std::vector<uint64_t>(peer.updateTimes.size(), expectedInterval));
        }

        std::vector<uint64_t> expectedUpdates; // [ns]
        for (int step = 1; step <= lastStep; ++step) {
            if (liveStream || step <= 11 || std::find(imageSteps.begin(), imageSteps.end(), step) != imageSteps.end()) {
                expectedUpdates.push_back(static_cast<uint64_t>(step) * stepDuration);
            }
        }
        EXPECT_EQ(peer.updateTimes, expectedUpdates);
        EXPECT_EQ(peer.inputTimes, liveStream ? expectedUpdates : std::vector<uint64_t>{});
    }
};

void configurePeer(VizInterface& viz, const MockVizard& peer)
{
    viz.reqComAddress = "127.0.0.1";
    viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
}

void configureCamera(VizInterface& viz, Message<CameraConfigMsgPayload>& camera, uint64_t interval)
{
    CameraConfigMsgPayload payload{};
    payload.cameraID = cameraId;
    payload.isOn = 1;
    payload.renderRate = interval;
    camera.write(&payload, 0, 0);
    viz.addCamMsgToModule(&camera);
}

class VizInterfaceMissingReply : public testing::TestWithParam<ReplyFault>
{};

/*! @brief Drop one reply without a caller deadline. Bound each fault in its own CTest process. */
TEST_P(VizInterfaceMissingReply, BoundMissingReplies)
{
    const auto& failure = GetParam();
    MockVizard peer(failure);
    Message<CameraConfigMsgPayload> camera;
    VizInterface viz;
    configurePeer(viz, peer);
    configureCamera(viz, camera, stepDuration);
    viz.noDisplay = true;
    viz.startupTimeoutMs = 4000;  // [ms] Allow loopback connection setup under parallel load.
    viz.headlessTimeoutMs = 1000; // [ms]
    try {
        viz.Reset(0);
        viz.UpdateState(stepDuration);
        viz.UpdateState(2 * stepDuration);
        FAIL() << "Expected a timeout";
    } catch (const BasiliskError& error) {
        const std::string reason = error.what();
        EXPECT_NE(reason.find("Timed out"), std::string::npos) << reason;
        EXPECT_NE(reason.find(failure.request), std::string::npos) << reason;
        EXPECT_NE(reason.find(peer.address), std::string::npos) << reason;
    }
    EXPECT_THROW(viz.waitForConnection(0), BasiliskError);
    peer.stop();
    EXPECT_TRUE(peer.error.empty()) << peer.error;
    EXPECT_EQ(static_cast<size_t>(std::count(peer.requests.begin(), peer.requests.end(), failure.request)),
              failure.occurrence);
}

INSTANTIATE_TEST_SUITE_P(VizInterfaceConnection,
                         VizInterfaceMissingReply,
                         testing::Values(ReplyFault{ "PING", 1, {} },
                                         ReplyFault{ "PING", 2, {} },
                                         ReplyFault{ "SIM_UPDATE", 1, {} },
                                         ReplyFault{ "SIM_UPDATE", 2, {} },
                                         ReplyFault{ imageRequest, 1, {} },
                                         ReplyFault{ "PING", 3, {} }),
                         [](const testing::TestParamInfo<ReplyFault>& info) {
                             return info.param.request + "_" + std::to_string(info.param.occurrence);
                         });

/*! @brief A live viewer can disconnect during any request after the first scene acknowledgement. */
TEST(VizInterfaceConnection, LiveDisconnectAfterFirstAcknowledgement)
{
    Message<CameraConfigMsgPayload> camera;
    VizInterface viz;
    viz.liveStream = true;
    configureCamera(viz, camera, stepDuration);
    for (const auto& fault : { ReplyFault{ "SIM_UPDATE", 2, {} },
                               ReplyFault{ "REQUEST_INPUT", 1, {} },
                               ReplyFault{ imageRequest, 1, {} } }) {
        SCOPED_TRACE(fault.request);
        MockVizard peer(fault);
        configurePeer(viz, peer);
        viz.Reset(0);
        // Leave interactive waits unlimited. CTest bounds the process if a disconnect goes unnoticed.
        try {
            viz.UpdateState(stepDuration);
            viz.UpdateState(2 * stepDuration);
            FAIL() << "Expected a live viewer disconnect";
        } catch (const BasiliskError& error) {
            const std::string reason = error.what();
            EXPECT_NE(reason.find("disconnected"), std::string::npos) << reason;
            EXPECT_NE(reason.find(fault.request), std::string::npos) << reason;
            EXPECT_NE(reason.find(peer.address), std::string::npos) << reason;
        }
        EXPECT_THROW(viz.waitForConnection(0), BasiliskError);
        peer.stop();
        ASSERT_TRUE(peer.error.empty()) << peer.error;
        ASSERT_FALSE(peer.requests.empty());
        EXPECT_EQ(peer.requests.back(), fault.request);
        EXPECT_EQ(static_cast<size_t>(std::count(peer.requests.begin(), peer.requests.end(), fault.request)),
                  fault.occurrence);
    }

    MockVizard replacement;
    configurePeer(viz, replacement);
    viz.Reset(0);
    EXPECT_NO_THROW(viz.UpdateState(stepDuration));
}

/*! @brief The initial PONG does not end the startup deadline. Later interactive pauses are unrestricted. */
TEST(VizInterfaceConnection, InteractiveDeadlineEndsAtFirstAcknowledgement)
{
    MockVizard runningPeer;
    MockVizard startingPeer;
    VizInterface running;
    VizInterface starting;
    configurePeer(running, runningPeer);
    configurePeer(starting, startingPeer);
    running.liveStream = true;
    starting.liveStream = true;
    running.startupTimeoutMs = 4000; // [ms]
    starting.startupTimeoutMs = running.startupTimeoutMs;
    running.Reset(0);
    running.UpdateState(stepDuration);
    starting.Reset(0);

    // Pause both sessions across the same interval, with only one first frame acknowledged.
    std::this_thread::sleep_for(std::chrono::milliseconds(starting.startupTimeoutMs + 20)); // [ms]
    EXPECT_THROW(starting.UpdateState(stepDuration), BasiliskError);
    EXPECT_NO_THROW(running.UpdateState(2 * stepDuration));
    startingPeer.stop();
    runningPeer.stop();
    EXPECT_TRUE(startingPeer.error.empty()) << startingPeer.error;
    EXPECT_TRUE(runningPeer.error.empty()) << runningPeer.error;
    EXPECT_TRUE(startingPeer.updateTimes.empty());
    EXPECT_EQ(runningPeer.updateTimes.size(), 2U);
}

/*! @brief Validate cameras before attempting to connect, allowing delayed first writes. */
TEST(VizInterfaceConnection, RejectUnusableHeadlessConfiguration)
{
    Message<CameraConfigMsgPayload> camera;
    VizInterface viz;
    viz.noDisplay = true;
    viz.reqComProtocol = "invalid";
    auto expectConfigurationError = [&viz]() {
        try {
            viz.Reset(0);
            FAIL() << "Expected a headless configuration error";
        } catch (const BasiliskError& error) {
            EXPECT_NE(std::string(error.what()).find("noDisplay"), std::string::npos) << error.what();
        }
    };
    expectConfigurationError();
    viz.addCamMsgToModule(&camera);
    viz.cameraConfInMsgs[0].unsubscribe();
    expectConfigurationError();
}

/*! @brief The publisher must release its port on reset, explicit close, partial startup and destruction. */
std::string availablePublisherEndpoint()
{
    std::string endpoint;
    {
        zmq::context_t context;
        zmq::socket_t probe(context, zmq::socket_type::pub);
        probe.bind("tcp://127.0.0.1:*");
        endpoint = probe.get(zmq::sockopt::last_endpoint);
        probe.unbind(endpoint);
    }
    return endpoint;
}

TEST(VizInterfaceConnection, ReuseBroadcastPort)
{
    const auto endpoint = availablePublisherEndpoint();
    {
        VizInterface viz;
        viz.broadcastStream = true;
        viz.pubComAddress = "127.0.0.1";
        viz.pubPortNumber = endpoint.substr(endpoint.rfind(':') + 1);
        viz.Reset(0);
        viz.Reset(0);
        viz.closeConnection();
        viz.closeConnection();
        viz.liveStream = true;
        viz.reqComProtocol = "invalid";
        EXPECT_THROW(viz.Reset(0), BasiliskError);
        {
            zmq::context_t context;
            zmq::socket_t probe(context, zmq::socket_type::pub);
            probe.bind(endpoint);
        }
        viz.liveStream = false;
        viz.Reset(0);
    }
    zmq::context_t context;
    zmq::socket_t probe(context, zmq::socket_type::pub);
    EXPECT_NO_THROW(probe.bind(endpoint));
}

// Join after the first scene has already gone by. Force refreshes and then
// suppress them to exercise both paths without a wall-clock sleep.
enum class BroadcastOutputs
{
    Publisher,
    Recording,
    RecordingAndDirect
};

class VizInterfaceBroadcast : public testing::TestWithParam<BroadcastOutputs>
{};

TEST_P(VizInterfaceBroadcast, LateJoinAndIndependentRecording)
{
    using Frame = vizProtobufferMessage::VizMessage;
    const auto endpoint = availablePublisherEndpoint();
    Message<SCStatesMsgPayload> state;
    SCStatesMsgPayload payload{};
    state.write(&payload, 0, 0);
    Message<EpochMsgPayload> epoch;
    std::unique_ptr<MockVizard> peer;
    VizInterface viz;
    if (GetParam() == BroadcastOutputs::RecordingAndDirect) {
        peer = std::make_unique<MockVizard>();
        configurePeer(viz, *peer);
        viz.liveStream = true;
    }
    viz.epochInMsg.subscribeTo(&epoch);
    viz.broadcastStream = true;
    viz.pubComAddress = "127.0.0.1";
    viz.pubPortNumber = endpoint.substr(endpoint.rfind(':') + 1);
    viz.saveFile = GetParam() != BroadcastOutputs::Publisher;
    viz.protoFilename = "broadcast-" + viz.pubPortNumber + ".bin";
    viz.broadcastSettingsSendDelay = 0; // [s]
    auto& craft = viz.scData.emplace_back();
    craft.spacecraftName = "bus";
    craft.modelDictionaryKey = "3USat";
    craft.scStateInMsg.subscribeTo(&state);
    craft.spacecraftSprite = "CIRCLE 0 0 255 255";
    craft.hasSpriteStyle = true;
    craft.spriteStyle.size = 8;          // [-]
    craft.spriteStyle.fillBlinkHz = 1.5; // [Hz]
    GenericStorage storage{};
    storage.label = "Battery";
    storage.units = "J";
    craft.genericStorageList.push_back(&storage);
    LocationPbMsg station{};
    station.stationName = "A";
    station.parentBodyName = "bus";
    station.gHat_P[0] = 1;   // [-]
    station.markerScale = 2; // [-]
    QuadMap map{};
    map.ID = 7;
    map.parentBodyName = "bus";
    map.vertices = { 0, 0, 0, 0, 1, 0, 1, 1, 0, 1, 0, 0 }; // [m]
    map.color = { 10, 20, 30, 255 };
    VizEventDialog dialog{};
    dialog.displayString = "Start";
    viz.Reset(0);
    viz.locations.push_back(station);
    viz.quadMaps.push_back(&map);
    viz.vizEventDialogs.push_back(&dialog);
    viz.UpdateState(stepDuration);

    // Partial updates inherit the geometry, even if nobody is listening yet.
    station.label = "Ready";
    station.markerScale = 0; // [-] Inherit the previous scale.
    station.parentBodyName.clear();
    viz.locations.push_back(station);
    QuadMap change{};
    change.ID = map.ID;
    change.isHidden = true;
    viz.quadMaps.push_back(&change);
    viz.UpdateState(2 * stepDuration);

    zmq::context_t context;
    zmq::socket_t subscriber(context, zmq::socket_type::sub);
    subscriber.set(zmq::sockopt::subscribe, "SIM_UPDATE");
    subscriber.set(zmq::sockopt::rcvtimeo, 20); // [ms]
    subscriber.connect(endpoint);
    auto receive = [&subscriber](Frame& frame) {
        zmq::message_t topic, data;
        if (!subscriber.recv(topic))
            return false;
        require(topic.to_string() == "SIM_UPDATE" && subscriber.get(zmq::sockopt::rcvmore), "Missing broadcast topic");
        require(subscriber.recv(data).has_value() && frame.ParseFromString(data.to_string()), "Missing scene");
        return true;
    };
    uint64_t step = 2;
    auto advance = [&] {
        storage.currentValue = static_cast<double>(++step); // [J]
        viz.UpdateState(step * stepDuration);
    };
    Frame snapshot;
    do {
        advance();
        ASSERT_LT(step, 100u) << "SUB did not connect to the publisher";
    } while (!receive(snapshot));
    subscriber.set(zmq::sockopt::rcvtimeo, 2000); // [ms]
    while (snapshot.currenttime().simtimeelapsed() < static_cast<double>(step * stepDuration)) {
        // A slow connection may have delivered a previous attempt.
        ASSERT_TRUE(receive(snapshot));
    }
    ASSERT_TRUE(snapshot.has_settings());
    EXPECT_FALSE(snapshot.requiressetup());
    ASSERT_TRUE(snapshot.has_epoch());
    ASSERT_EQ(snapshot.spacecraft_size(), 1);
    EXPECT_EQ(snapshot.spacecraft(0).modeldictionarykey(), "3USat");
    EXPECT_EQ(snapshot.spacecraft(0).spritestyle().size(), 8);
    ASSERT_EQ(snapshot.spacecraft(0).storagedevices_size(), 1);
    EXPECT_EQ(snapshot.spacecraft(0).storagedevices(0).units(), "J");
    EXPECT_EQ(snapshot.spacecraft(0).storagedevices(0).currentvalue(), step);
    ASSERT_EQ(snapshot.locations_size(), 1);
    EXPECT_EQ(snapshot.locations(0).parentbodyname(), "bus");
    EXPECT_EQ(snapshot.locations(0).markerscale(), 2);
    EXPECT_EQ(snapshot.locations(0).label(), "Ready");
    ASSERT_EQ(snapshot.quadmaps_size(), 1);
    EXPECT_TRUE(snapshot.quadmaps(0).ishidden());
    EXPECT_EQ(snapshot.quadmaps(0).vertices_size(), 12);
    EXPECT_EQ(snapshot.quadmaps(0).color_size(), 4);
    EXPECT_EQ(snapshot.vizeventdialogs_size(), 0);

    viz.broadcastSettingsSendDelay = 3600; // [s]
    advance();
    const auto telemetryStep = step;
    Frame telemetry;
    ASSERT_TRUE(receive(telemetry));
    EXPECT_FALSE(telemetry.has_settings());
    EXPECT_TRUE(telemetry.requiressetup());
    EXPECT_FALSE(telemetry.has_epoch());
    EXPECT_EQ(telemetry.locations_size(), 0);
    EXPECT_EQ(telemetry.quadmaps_size(), 0);
    ASSERT_EQ(telemetry.spacecraft_size(), 1);
    ASSERT_EQ(telemetry.spacecraft(0).storagedevices_size(), 1);
    EXPECT_TRUE(telemetry.spacecraft(0).storagedevices(0).units().empty());
    EXPECT_EQ(telemetry.spacecraft(0).storagedevices(0).currentvalue(), step);

    // Genuine changes on a refresh step must reach all outputs.
    EpochMsgPayload date{};
    date.year = 2050; // [year]
    epoch.write(&date, 0, (step + 1) * stepDuration);
    viz.broadcastSettingsSendDelay = 0; // [s]
    craft.spriteStyle.size = 12;        // [-]
    advance();
    const auto styledStep = step;
    ASSERT_TRUE(receive(snapshot));
    ASSERT_EQ(snapshot.spacecraft_size(), 1);
    EXPECT_TRUE(snapshot.has_settings());
    EXPECT_EQ(snapshot.epoch().year(), date.year);
    EXPECT_EQ(snapshot.spacecraft(0).spritestyle().size(), 12);

    // A plain replacement reaches all outputs once. The following broadcast
    // setup must replay the replacement even though the recording stays sparse.
    craft.hasSpriteStyle = false;
    craft.spacecraftSprite = "CIRCLE 255 255 0 255";
    const auto plainStep = step + 1;
    Frame::SpriteStyle plain;
    plain.set_fillcolor("\xff\xff\x00\xff", 4);
    plain.set_edgecolor(std::string(4, '\0'));
    for (int i = 0; i < 2; ++i) {
        advance();
        ASSERT_TRUE(receive(snapshot));
        ASSERT_TRUE(snapshot.has_settings());
        ASSERT_EQ(snapshot.spacecraft_size(), 1);
        EXPECT_EQ(snapshot.spacecraft(0).spacecraftsprite(), "CIRCLE 0 0 255 255");
        EXPECT_EQ(snapshot.spacecraft(0).spritestyle().SerializeAsString(), plain.SerializeAsString());
    }
    viz.closeConnection();
    if (!viz.saveFile) {
        return;
    }
    if (peer) {
        peer->stop();
        ASSERT_TRUE(peer->error.empty()) << peer->error;
        ASSERT_EQ(peer->scenes.size(), step);
    }

    std::ifstream file(viz.protoFilename, std::ios::binary);
    const std::string recording(std::istreambuf_iterator<char>(file), {});
    file.close();
    std::remove(viz.protoFilename.c_str());
    google::protobuf::io::CodedInputStream stream(reinterpret_cast<const uint8_t*>(recording.data()),
                                                  static_cast<int>(recording.size()));
    for (uint64_t i = 1; i <= step; ++i) {
        uint32_t size;
        std::string bytes;
        Frame saved;
        ASSERT_TRUE(stream.ReadVarint32(&size));
        ASSERT_TRUE(stream.ReadString(&bytes, static_cast<int>(size)));
        ASSERT_TRUE(saved.ParseFromString(bytes));
        ASSERT_EQ(saved.spacecraft_size(), 1);
        EXPECT_EQ(saved.has_settings(), i == 1);
        EXPECT_FALSE(saved.requiressetup());
        EXPECT_EQ(saved.has_epoch(), i == 1 || i == styledStep);
        if (peer) {
            EXPECT_EQ(peer->scenes[i - 1], bytes);
        }
        EXPECT_EQ(saved.locations_size(), i <= 2 ? 1 : 0);
        EXPECT_EQ(saved.quadmaps_size(), i <= 2 ? 1 : 0);
        if (i == 2) {
            ASSERT_EQ(saved.quadmaps_size(), 1);
            EXPECT_EQ(saved.quadmaps(0).vertices_size(), 0);
        }
        EXPECT_EQ(saved.vizeventdialogs_size(), i == 1 ? 1 : 0);
        const auto& sc = saved.spacecraft(0);
        EXPECT_EQ(sc.has_spritestyle(), i == 1 || i == styledStep || i == plainStep);
        EXPECT_EQ(sc.modeldictionarykey().empty(), i != 1);
        ASSERT_EQ(sc.storagedevices_size(), 1);
        EXPECT_EQ(sc.storagedevices(0).units().empty(), i != 1);
        if (i > 2) {
            EXPECT_EQ(sc.storagedevices(0).currentvalue(), i);
        }
        if (i == telemetryStep) {
            telemetry.clear_requiressetup();
            EXPECT_EQ(bytes, telemetry.SerializeAsString());
        }
        if (i == styledStep) {
            EXPECT_EQ(saved.epoch().year(), date.year);
            EXPECT_EQ(sc.spritestyle().size(), 12);
        }
        if (i == plainStep) {
            EXPECT_EQ(sc.spritestyle().SerializeAsString(), plain.SerializeAsString());
        }
    }
    EXPECT_EQ(stream.CurrentPosition(), recording.size());
}

INSTANTIATE_TEST_SUITE_P(
    Modes,
    VizInterfaceBroadcast,
    testing::Values(BroadcastOutputs::Publisher, BroadcastOutputs::Recording, BroadcastOutputs::RecordingAndDirect),
    [](const testing::TestParamInfo<BroadcastOutputs>& info) {
        if (info.param == BroadcastOutputs::Publisher) {
            return "BroadcastOnly";
        }
        return info.param == BroadcastOutputs::Recording ? "WithRecording" : "WithRecordingAndDirect";
    });

/*! @brief Reuse subscribed outputs and read a new epoch even if its timestamp did not change. */
TEST(VizInterfaceMessages, LegacyRadiusAndModernDimensions)
{
    MockVizard peer;
    Message<SCStatesMsgPayload> state;
    SCStatesMsgPayload payload{};
    state.write(&payload, 0, 0);
    MultiShape legacy{};
    legacy.radius = 1.5; // [m]
    MultiShape modern{};
    modern.dimensions[0] = 4.0; // [m]
    modern.dimensions[1] = 5.0; // [m]
    modern.dimensions[2] = 6.0; // [m]

    VizInterface viz;
    configurePeer(viz, peer);
    viz.liveStream = true;
    auto& spacecraft = viz.scData.emplace_back();
    spacecraft.scStateInMsg.subscribeTo(&state);
    spacecraft.msmInfo.msmList = { &legacy, &modern };
    viz.Reset(0);
    viz.UpdateState(stepDuration);
    peer.stop();

    ASSERT_TRUE(peer.error.empty()) << peer.error;
    ASSERT_EQ(peer.scenes.size(), 1u);
    vizProtobufferMessage::VizMessage frame;
    ASSERT_TRUE(frame.ParseFromString(peer.scenes.front()));
    ASSERT_EQ(frame.spacecraft_size(), 1);
    const auto& shapes = frame.spacecraft(0).multishapes();
    ASSERT_EQ(shapes.size(), 2);
    // Inspect field 3 without using the deprecated generated getter.
    const auto* radius = shapes[0].GetDescriptor()->FindFieldByNumber(3);
    ASSERT_NE(radius, nullptr);
    EXPECT_DOUBLE_EQ(shapes[0].GetReflection()->GetDouble(shapes[0], radius), legacy.radius);
    EXPECT_FALSE(shapes[1].GetReflection()->HasField(shapes[1], radius));
    ASSERT_EQ(shapes[1].dimensions_size(), 3);
    for (int i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(shapes[1].dimensions(i), modern.dimensions[i]);
    }
}

/*! @brief Live setup snapshots must preserve the absolute scales computed by the Python properties. */
TEST(VizInterfaceMessages, LiveModelSizeSnapshots)
{
    MockVizard peer;
    VizInterface viz;
    configurePeer(viz, peer);
    viz.liveStream = true;
    Message<SCStatesMsgPayload> state;
    SCStatesMsgPayload payload{};
    state.write(&payload, 0, 0);
    auto& craft = viz.scData.emplace_back();
    craft.scStateInMsg.subscribeTo(&state);
    craft.modelDictionaryKey = "3USat";
    GenericStorage battery{};
    battery.units = "J";
    craft.genericStorageList.push_back(&battery);
    viz.settings.spacecraftSizeMultiplier = 10.0;             // [-] 2x in Planet View
    viz.settings.spacecraftHelioViewSizeMultiplier = 2.5;     // [-] 0.5x in Solar System View
    viz.settings.celestialBodyHelioViewSizeMultiplier = 10.0; // [-] 1x in Solar System View
    viz.Reset(0);
    viz.UpdateState(stepDuration);
    battery.currentValue = 42; // [J]
    viz.UpdateState(2 * stepDuration);
    viz.settings.dataFresh = true;
    viz.UpdateState(3 * stepDuration);
    peer.stop();

    ASSERT_TRUE(peer.error.empty()) << peer.error;
    ASSERT_EQ(peer.scenes.size(), 3u);
    for (std::size_t index = 0; index < peer.scenes.size(); ++index) {
        vizProtobufferMessage::VizMessage frame;
        ASSERT_TRUE(frame.ParseFromString(peer.scenes[index]));
        ASSERT_EQ(frame.has_settings(), index != 1);
        ASSERT_EQ(frame.spacecraft_size(), 1);
        const auto& sc = frame.spacecraft(0);
        EXPECT_EQ(sc.modeldictionarykey(), index == 1 ? "" : "3USat");
        ASSERT_EQ(sc.storagedevices_size(), 1);
        EXPECT_EQ(sc.storagedevices(0).units(), index == 1 ? "" : "J");
        EXPECT_EQ(sc.storagedevices(0).currentvalue(), index == 0 ? 0 : 42);
        if (frame.has_settings()) {
            EXPECT_DOUBLE_EQ(frame.settings().spacecraftsizemultiplier(), 10.0);
            EXPECT_DOUBLE_EQ(frame.settings().spacecrafthelioviewsizemultiplier(), 2.5);
            EXPECT_DOUBLE_EQ(frame.settings().celestialbodyhelioviewsizemultiplier(), 10.0);
        }
    }
}

TEST(VizInterfaceMessages, ClearSessionData)
{
    vizProtobufferMessage::VizInput input;
    input.mutable_keyinputs()->set_keys("a");
    MockVizard peer({ "REQUEST_INPUT", 1, { "VIZARD_INPUT", input.SerializeAsString() } });
    Message<CameraConfigMsgPayload> camera;
    Message<EpochMsgPayload> epoch;
    VizInterface viz;
    configurePeer(viz, peer);
    configureCamera(viz, camera, stepDuration);
    viz.liveStream = true;
    viz.epochInMsg.subscribeTo(&epoch);
    EpochMsgPayload date{};
    date.year = 2041; // [year]
    epoch.write(&date, 0, 0);
    auto image = viz.opnavImageOutMsgs[0]->addSubscriber();
    auto user = viz.userInputMsg.addSubscriber();
    viz.Reset(0);
    viz.UpdateState(stepDuration);
    ASSERT_TRUE(image().valid);
    ASSERT_EQ(user().keyboardInput, "a");
    date.year += 1; // [year]
    epoch.write(&date, 0, 0);
    viz.Reset(0);
    EXPECT_FALSE(image.isWritten());
    EXPECT_FALSE(user.isWritten());
    EXPECT_TRUE(viz.opnavImageOutMsgs[0]->isLinked());
    EXPECT_TRUE(viz.userInputMsg.isLinked());
    EXPECT_EQ(image().imagePointer, nullptr);
    EXPECT_FALSE(image().valid);
    EXPECT_TRUE(user().keyboardInput.empty());
    viz.UpdateState(stepDuration);
    EXPECT_TRUE(image().valid);
    EXPECT_TRUE(user.isWritten());
    peer.stop();
    ASSERT_EQ(peer.scenes.size(), 2U);
    vizProtobufferMessage::VizMessage scene;
    ASSERT_TRUE(scene.ParseFromString(peer.scenes.back()));
    EXPECT_EQ(scene.epoch().year(), date.year);
}

/*! @brief The next exposure receives changes published on an unsent headless step. */
TEST(VizInterfaceMessages, RetainPendingConfiguration)
{
    MockVizard peer;
    Message<CameraConfigMsgPayload> camera;
    Message<EpochMsgPayload> epoch;
    VizInterface viz;
    configurePeer(viz, peer);
    configureCamera(viz, camera, 15 * stepDuration);
    viz.noDisplay = true;
    viz.epochInMsg.subscribeTo(&epoch);
    viz.Reset(0);
    for (uint64_t step = 1; step <= 11; ++step) {
        viz.UpdateState(step * stepDuration);
    }
    EpochMsgPayload date{};
    date.year = 2050; // [year]
    epoch.write(&date, 0, 12 * stepDuration);
    VizEventDialog dialog;
    dialog.displayString = "Ready";
    viz.vizEventDialogs.push_back(&dialog);
    viz.settings.dataFresh = true;
    viz.UpdateState(12 * stepDuration);
    ASSERT_TRUE(viz.settings.dataFresh);
    ASSERT_TRUE(viz.epochMsgStatus.dataFresh);
    ASSERT_EQ(viz.vizEventDialogs.size(), 1U);
    viz.UpdateState(15 * stepDuration);
    peer.stop();
    ASSERT_EQ(peer.scenes.size(), 12U);
    vizProtobufferMessage::VizMessage scene;
    ASSERT_TRUE(scene.ParseFromString(peer.scenes.back()));
    EXPECT_EQ(scene.epoch().year(), date.year);
    EXPECT_TRUE(scene.has_settings());
    ASSERT_EQ(scene.vizeventdialogs_size(), 1);
    EXPECT_EQ(scene.vizeventdialogs(0).displaystring(), "Ready");
}

/*! @brief Preserve the previous file on failure and record every task step without consuming viewer changes. */
TEST(VizInterfaceMessages, HeadlessRecording)
{
    for (bool reject : { true, false }) {
        MockVizard peer(reject ? ReplyFault{ "SIM_UPDATE", 1, { "ERROR" } } : ReplyFault{});
        Message<CameraConfigMsgPayload> camera;
        VizInterface viz;
        configurePeer(viz, peer);
        configureCamera(viz, camera, 15 * stepDuration);
        Message<SCStatesMsgPayload> state;
        SCStatesMsgPayload payload{};
        state.write(&payload, 0, 0);
        auto& craft = viz.scData.emplace_back();
        craft.scStateInMsg.subscribeTo(&state);
        craft.modelDictionaryKey = "3USat";
        craft.spacecraftSprite = "CIRCLE";
        craft.hasSpriteStyle = true;
        craft.spriteStyle.size = 8; // [-]
        Message<EpochMsgPayload> epoch;
        viz.epochInMsg.subscribeTo(&epoch);
        VizEventDialog dialog;
        dialog.displayString = "Ready";
        viz.noDisplay = true;
        viz.saveFile = true;
        viz.protoFilename = "headless-" + viz.reqPortNumber + ".bin";
        const std::string original = "previous recording";
        std::ofstream(viz.protoFilename, std::ios::binary) << original;
        viz.Reset(0);
        if (reject) {
            EXPECT_THROW(viz.UpdateState(stepDuration), BasiliskError);
        } else {
            for (uint64_t step = 1; step <= 30; ++step) {
                if (step == 12) {
                    EpochMsgPayload date{};
                    date.year = 2050; // [year]
                    epoch.write(&date, 0, step * stepDuration);
                    viz.settings.dataFresh = true;
                    viz.vizEventDialogs.push_back(&dialog);
                    craft.hasSpriteStyle = false;
                    craft.spacecraftSprite = "CIRCLE 255 255 0";
                }
                viz.UpdateState(step * stepDuration);
            }
        }
        peer.stop();
        viz.noDisplay = false;
        viz.saveFile = false;
        viz.Reset(0);
        std::ifstream file(viz.protoFilename, std::ios::binary);
        const std::string recording(std::istreambuf_iterator<char>(file), {});
        file.close();
        std::remove(viz.protoFilename.c_str());
        if (reject) {
            EXPECT_EQ(recording, original);
            continue;
        }
        google::protobuf::io::CodedInputStream stream(reinterpret_cast<const uint8_t*>(recording.data()),
                                                      static_cast<int>(recording.size()));
        size_t sent = 0;
        for (uint64_t step = 1; step <= 30; ++step) {
            uint32_t size;
            ASSERT_TRUE(stream.ReadVarint32(&size));
            std::string frame;
            ASSERT_TRUE(stream.ReadString(&frame, static_cast<int>(size)));
            vizProtobufferMessage::VizMessage parsed;
            ASSERT_TRUE(parsed.ParseFromString(frame));
            EXPECT_EQ(parsed.currenttime().simtimeelapsed(), step * stepDuration);
            EXPECT_EQ(parsed.vizeventdialogs_size(), step == 12 ? 1 : 0);
            EXPECT_EQ(parsed.has_settings(), step == 1 || step == 12);
            EXPECT_EQ(parsed.has_epoch(), step == 1 || step == 12);
            ASSERT_EQ(parsed.spacecraft_size(), 1);
            EXPECT_EQ(parsed.spacecraft(0).modeldictionarykey().empty(), !parsed.has_settings());
            if (step == 15) {
                ASSERT_LT(sent, peer.scenes.size());
                vizProtobufferMessage::VizMessage scene;
                ASSERT_TRUE(scene.ParseFromString(peer.scenes[sent++]));
                EXPECT_EQ(scene.epoch().year(), 2050); // [year]
                EXPECT_TRUE(scene.has_settings());
                ASSERT_EQ(scene.spacecraft_size(), 1);
                EXPECT_EQ(scene.spacecraft(0).modeldictionarykey(), "3USat");
                EXPECT_EQ(scene.spacecraft(0).spacecraftsprite(), "CIRCLE");
                EXPECT_EQ(scene.spacecraft(0).spritestyle().fillcolor(), std::string("\xff\xff\x00\xff", 4));
                EXPECT_EQ(scene.spacecraft(0).spritestyle().size(), 0);
                ASSERT_EQ(scene.vizeventdialogs_size(), 1);
                EXPECT_EQ(scene.vizeventdialogs(0).displaystring(), "Ready");
            } else if (step <= 11 || step == 30) {
                ASSERT_LT(sent, peer.scenes.size());
                EXPECT_EQ(frame, peer.scenes[sent++]);
            }
        }
        EXPECT_EQ(sent, peer.scenes.size());
        EXPECT_EQ(stream.CurrentPosition(), recording.size());
    }
}

/*! @brief Reject malformed replies to either PING before sending any simulation data. */
TEST(VizInterfaceConnection, RejectInvalidPong)
{
    const std::vector<ReplyFault> faults = { { "PING", 1, { "NOPE" } }, { "PING", 2, { "PONG!" } } };
    for (const auto& fault : faults) {
        MockVizard peer(fault);
        VizInterface viz;
        viz.liveStream = true;
        viz.deferConnection = true;
        viz.reqComAddress = "127.0.0.1";
        viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
        viz.Reset(0);
        if (fault.occurrence == 2) {
            ASSERT_TRUE(viz.waitForConnection(-1));
        }
        try {
            if (fault.occurrence == 1) {
                viz.waitForConnection(-1);
            } else {
                viz.UpdateState(stepDuration);
            }
            FAIL() << "Expected vizInterface to reject a malformed PONG";
        } catch (const BasiliskError& error) {
            EXPECT_NE(std::string(error.what()).find("Expected a single PONG"), std::string::npos);
        }
        peer.stop();
        EXPECT_TRUE(peer.error.empty()) << peer.error;
        EXPECT_TRUE(peer.updateTimes.empty());
    }
}

/*! @brief Reject an incompatible scene before requesting input or images, including after a good frame. */
TEST(VizInterfaceConnection, ReportSceneMismatch)
{
    const std::string reason = "Expected 10 spacecraft, received 100.";
    for (std::size_t rejected : { 1u, 2u }) {
        SCOPED_TRACE(rejected);
        MockVizard peer({ "SIM_UPDATE", rejected, { "SCENE_MISMATCH", reason } });
        Message<CameraConfigMsgPayload> camera;
        VizInterface viz;
        configurePeer(viz, peer);
        configureCamera(viz, camera, stepDuration);
        viz.liveStream = true;
        viz.Reset(0);
        viz.setCommunicationDeadline(2000); // [ms]
        if (rejected == 2) {
            viz.UpdateState(stepDuration);
        }
        try {
            viz.UpdateState(rejected * stepDuration);
            FAIL() << "Expected an incompatible live scene to stop the exchange";
        } catch (const BasiliskError& error) {
            const std::string message = error.what();
            EXPECT_NE(message.find("SIM_UPDATE"), std::string::npos);
            EXPECT_NE(message.find(peer.address), std::string::npos);
            EXPECT_NE(message.find(reason), std::string::npos);
            EXPECT_NE(message.find("Restart Vizard"), std::string::npos);
        }
        EXPECT_THROW(viz.waitForConnection(0), BasiliskError);
        peer.stop();
        EXPECT_TRUE(peer.error.empty()) << peer.error;
        EXPECT_EQ(peer.updateTimes.size(), rejected);
        EXPECT_EQ(peer.inputTimes.size(), rejected - 1);
        EXPECT_EQ(peer.imageRequests.size(), rejected - 1);
    }
}

/*! @brief A malformed second reply must not overwrite the previous message on the affected stream. */
TEST(VizInterfaceConnection, RejectMalformedReplies)
{
    const std::vector<ReplyFault> faults = {
        { "SIM_UPDATE", 2, { "OK", "extra" } },
        { "SIM_UPDATE", 2, { "OK!" } },
        { "SIM_UPDATE", 2, { "SCENE_MISMATCH" } },
        { "SIM_UPDATE", 2, { "SCENE_MISMATCH", "" } },
        { "SIM_UPDATE", 2, { "SCENE_MISMATCH", std::string(257, 'x') } },
        { "SIM_UPDATE", 2, { "SCENE_MISMATCH", "reason", "extra" } },
        { "SIM_UPDATE", 2, { "SCENE_MISMATCH", "invalid\nreason" } },
        { imageRequest, 2, { imageLength, "short" } },
        { imageRequest, 2, { std::string(4, '\0'), "" } },
        { imageRequest, 2, { std::string(4, '\xff'), imageBytes } },
        { "REQUEST_INPUT", 2, { "UNKNOWN", "" } },
        { "REQUEST_INPUT", 2, { "VIZARD_INPUT" } },
        { "REQUEST_INPUT", 2, { "VIZARD_INPUT", "\xff" } },
        { "REQUEST_INPUT", 2, { "VIZARD_INPUT", "", "extra" } },
        { imageRequest, 2, { imageLength + "!", imageBytes } },
        { imageRequest, 2, { imageLength } },
        { imageRequest, 2, { imageLength, imageBytes, "extra" } },
    };
    for (const auto& fault : faults) {
        SCOPED_TRACE(testing::PrintToString(fault.frames));
        MockVizard peer(fault);
        Message<CameraConfigMsgPayload> camera;
        CameraConfigMsgPayload payload = {};
        payload.cameraID = cameraId;
        payload.isOn = 1;
        payload.renderRate = stepDuration; // [ns]
        camera.write(&payload, 0, 0);
        VizInterface viz;
        viz.addCamMsgToModule(&camera);
        auto reader = viz.opnavImageOutMsgs[0]->addSubscriber();
        auto input = viz.userInputMsg.addSubscriber();
        viz.liveStream = true;
        viz.reqComAddress = "127.0.0.1";
        viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
        viz.Reset(0);
        viz.setCommunicationDeadline(2000); // [ms]
        viz.UpdateState(stepDuration);
        const auto first = reader();
        ASSERT_TRUE(first.valid);
        ASSERT_EQ(input.timeWritten(), stepDuration);
        try {
            viz.UpdateState(2 * stepDuration);
            FAIL() << "Expected vizInterface to reject the malformed reply";
        } catch (const BasiliskError& error) {
            EXPECT_NE(std::string(error.what()).find("Invalid Vizard"), std::string::npos);
            EXPECT_NE(std::string(error.what()).find(fault.request), std::string::npos);
            EXPECT_NE(std::string(error.what()).find(peer.address), std::string::npos);
        }
        peer.stop();
        ASSERT_TRUE(peer.error.empty()) << peer.error;
        if (fault.request != imageRequest) {
            EXPECT_EQ(input.timeWritten(), stepDuration);
        }
        EXPECT_EQ(reader().timeTag, stepDuration);
        EXPECT_EQ(reader().imagePointer, first.imagePointer);
    }
}

/*! @brief Each new headless peer needs startup updates even when the camera is paused. */
TEST(VizInterfaceConnection, ResetRestartsSceneUpdates)
{
    Message<CameraConfigMsgPayload> camera;
    CameraConfigMsgPayload payload = {};
    payload.isOn = 1;
    payload.renderRate = 0; // [ns]
    camera.write(&payload, 0, 0);
    VizInterface viz;
    viz.addCamMsgToModule(&camera);
    viz.noDisplay = true;
    viz.reqComAddress = "127.0.0.1";
    for (int session = 0; session < 2; ++session) {
        MockVizard peer;
        viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
        viz.Reset(0);
        viz.setCommunicationDeadline(2000); // [ms]
        for (uint64_t step = 0; step <= 12; ++step) {
            viz.UpdateState(step * stepDuration);
        }
        peer.stop();
        EXPECT_TRUE(peer.error.empty()) << peer.error;
        EXPECT_EQ(peer.updateTimes.size(), 11U);
        EXPECT_TRUE(peer.imageRequests.empty());
    }
}

/*! @brief Losing the peer after the handshake must not block the first simulation update. */
TEST(VizInterfaceConnection, RendererExitsBeforeFirstFrame)
{
    MockVizard peer;
    VizInterface viz;
    viz.liveStream = true;
    viz.deferConnection = true;
    viz.reqComAddress = "127.0.0.1";
    viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
    viz.Reset(0);
    viz.setCommunicationDeadline(0);           // [ms] Expire this handshake, then retry the queued request.
    EXPECT_FALSE(viz.waitForConnection(2000)); // [ms]
    viz.setCommunicationDeadline(5000);        // [ms]
    ASSERT_TRUE(viz.waitForConnection(-1));
    peer.stop();
    viz.setCommunicationDeadline(50); // [ms]
    try {
        viz.UpdateState(stepDuration);
        FAIL() << "Expected the first frame exchange to time out";
    } catch (const BasiliskError& error) {
        EXPECT_NE(std::string(error.what()).find("Timed out waiting for Vizard"), std::string::npos);
    }
    viz.Reset(0);                     // The peer has closed its socket.
    viz.setCommunicationDeadline(10); // [ms]
    EXPECT_FALSE(viz.waitForConnection(-1));
}

/*! @brief A timeout during the second camera reply preserves the first published image. */
TEST(VizInterfaceConnection, ImageTimeoutPreservesPublishedFrame)
{
    MockVizard peer({ imageRequest, 2, {} });
    VizInterface viz;
    Message<CameraConfigMsgPayload> camera;
    CameraConfigMsgPayload payload = {};
    payload.cameraID = cameraId;
    payload.isOn = 1;
    payload.renderRate = stepDuration; // [ns]
    camera.write(&payload, 0, 0);
    viz.addCamMsgToModule(&camera);
    auto reader = viz.opnavImageOutMsgs[0]->addSubscriber();
    viz.noDisplay = true;
    viz.reqComAddress = "127.0.0.1";
    viz.reqPortNumber = peer.address.substr(peer.address.rfind(':') + 1);
    viz.Reset(0);
    viz.UpdateState(stepDuration);
    const auto first = reader();
    ASSERT_TRUE(first.valid);
    ASSERT_NE(first.imagePointer, nullptr);
    viz.setCommunicationDeadline(100); // [ms]
    EXPECT_THROW(viz.UpdateState(2 * stepDuration), BasiliskError);
    peer.stop();
    ASSERT_EQ(peer.imageRequests.size(), 2U);
    const auto current = reader();
    EXPECT_TRUE(current.valid);
    EXPECT_EQ(current.timeTag, first.timeTag);
    ASSERT_EQ(current.imagePointer, first.imagePointer);
    ASSERT_EQ(viz.bskImagePtrs[0], current.imagePointer);
    ASSERT_EQ(current.imageBufferLength, static_cast<int>(imageBytes.size()));
    EXPECT_EQ(std::memcmp(current.imagePointer, imageBytes.data(), imageBytes.size()), 0);
}

/*! @brief An unwritten input must not cause division by zero or produce image messages. */
TEST_P(VizInterfaceCadence, UnwrittenConfiguration)
{
    this->checkScenario(CameraSetup::Unwritten, {});
}

/*! @brief Zero cadence is safe even when an explicitly configured camera is disabled. */
TEST_P(VizInterfaceCadence, ZeroCadenceCameraOff)
{
    this->checkScenario(CameraSetup::ZeroOff, {});
}

/*! @brief Zero cadence suppresses requests even when an explicitly configured camera is enabled. */
TEST_P(VizInterfaceCadence, ZeroCadenceCameraOn)
{
    this->checkScenario(CameraSetup::ZeroOn, {});
}

/*! @brief Positive cadence keeps its timing through and beyond the startup exchange. */
TEST_P(VizInterfaceCadence, PositiveCadence)
{
    this->checkScenario(CameraSetup::Configured, { 3, 6, 9, 12, 15, 18, 21 });
}

/*! @brief A disabled camera does not request images even with a positive cadence. */
TEST_P(VizInterfaceCadence, DisabledCamera)
{
    this->checkScenario(CameraSetup::Disabled, {});
}

/*! @brief A late first configuration starts images at the next matching simulation timestamp. */
TEST_P(VizInterfaceCadence, DelayedConfiguration)
{
    this->checkScenario(CameraSetup::Delayed, { 15, 18, 21 });
}

/*! @brief An unwritten second camera neither divides by zero nor suppresses an active camera. */
TEST_P(VizInterfaceCadence, MixedCamerasActiveFirst)
{
    this->checkScenario(CameraSetup::MixedActiveFirst, { 3, 6, 9, 12, 15, 18, 21 });
}

/*! @brief An unwritten first camera must not prevent a later active camera from producing images. */
TEST_P(VizInterfaceCadence, MixedCamerasUnwrittenFirst)
{
    this->checkScenario(CameraSetup::MixedUnwrittenFirst, { 3, 6, 9, 12, 15, 18, 21 });
}

/*! @brief Zero cadence pauses output writes without clearing the last image; positive cadence resumes them. */
TEST_P(VizInterfaceCadence, PauseAndResume)
{
    this->checkScenario(CameraSetup::PauseResume, { 3, 6, 15, 18, 21 });
}

INSTANTIATE_TEST_SUITE_P(Modes, VizInterfaceCadence, testing::Bool(), [](const testing::TestParamInfo<bool>& info) {
    return info.param ? "LiveStream" : "Headless";
});

} // namespace
