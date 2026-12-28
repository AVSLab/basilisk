/*
 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "architecture/messaging/msgHeader.h"
#include "architecture/messaging/ownedMessage.h"
#include "architecture/utilities/astroConstants.h"
#include "architecture/utilities/bskLogging.h"
#include "architecture/utilities/linearAlgebra.h"
#include "architecture/utilities/messageAge.h"
#include "architecture/utilities/rigidBodyKinematics.h"
#include "vizInterface.h"
#include <google/protobuf/io/coded_stream.h>

namespace {

constexpr int startupFrames = 11; // Acknowledged scene updates used by Vizard to place the planets.

/*! @brief Preserve field 3 for legacy callers that supply a radius.
 *  @param shape Outgoing shape message.
 *  @param radius Legacy radius in meters.
 */
void writeLegacyRadius(vizProtobufferMessage::VizMessage::MultiShape& shape, double radius)
{
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
    shape.set_radius(radius);
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
}

bool sameStyle(const VizSpriteStyleMsgPayload& a, const VizSpriteStyleMsgPayload& b)
{
    return a.size == b.size && a.edgeWidth == b.edgeWidth && a.fillBlinkHz == b.fillBlinkHz &&
           a.edgeBlinkHz == b.edgeBlinkHz && std::equal(std::begin(a.fillColor), std::end(a.fillColor), b.fillColor) &&
           std::equal(std::begin(a.edgeColor), std::end(a.edgeColor), b.edgeColor);
}

/*! @brief Convert a legacy sprite string to a steady fill at the fleet size.
 *  @param sprite Shape with optional RGB or RGBA channels.
 *  @param logger Logger for invalid channel lists.
 *  @return A complete replacement appearance with no outline or blinking.
 */
VizSpriteStyleMsgPayload plainSpriteStyle(const std::string& sprite, BSKLogger& logger)
{
    VizSpriteStyleMsgPayload style{};
    std::fill_n(style.fillColor, 4, 255);
    std::istringstream input(sprite);
    std::string shape;
    input >> shape;
    size_t count = 0;
    while (input >> std::ws && !input.eof()) {
        if (count == std::size(style.fillColor) || !(input >> style.fillColor[count])) {
            logger.bskError("vizInterface: Invalid sprite color in '%s'. Expected RGB or RGBA.", sprite.c_str());
        }
        ++count;
    }
    if (count == 1 || count == 2) {
        logger.bskError("vizInterface: Incomplete sprite color in '%s'. Expected RGB or RGBA.", sprite.c_str());
    }
    // Only legacy strings treat zero alpha as opaque. Style messages preserve zero alpha.
    if (style.fillColor[3] == 0) {
        style.fillColor[3] = 255;
    }
    return style;
}

template<typename Channels>
std::string rgbaBytes(const Channels& channels, BSKLogger& logger)
{
    std::string bytes;
    for (int channel : channels) {
        if (channel < 0 || channel > 255) {
            logger.bskLog(BSK_ERROR, "vizInterface: RGBA channel %d outside [0, 255].", channel);
        }
        bytes.push_back(static_cast<char>(channel));
    }
    return bytes;
}

int visibility(int value, BSKLogger& logger, const char* field)
{
    if (value < -1 || value > 1) {
        logger.bskLog(BSK_ERROR, "vizInterface: %s must be -1, 0 or 1, received %d.", field, value);
    }
    return value;
}

// Use the same spacecraft-relative data flow convention for antenna pulses and station links.
int dataActivity(std::vector<ReadFunctor<DataNodeUsageMsgPayload>>& inputs)
{
    int state = 0;
    for (auto& input : inputs) {
        if (input.isLinked() && input.isWritten()) {
            const double rate = input().baudRate; // [bit/s]
            if (rate < 0.0) {
                state |= 1;
            } else if (rate > 0.0) {
                state |= 2;
            }
        }
    }
    return state;
}

void writeLocationLinks(vizProtobufferMessage::VizMessage::Spacecraft& output,
                        const VizSpacecraftData& spacecraft,
                        BSKLogger& logger)
{
    const int mode = spacecraft.showLocationCommLines;
    if (mode < -1 || mode > 2) {
        logger.bskLog(BSK_ERROR, "vizInterface: invalid spacecraft showLocationCommLines %d.", mode);
    }
    output.set_showlocationcommlines(mode);
    for (auto* link : spacecraft.locationLinks) {
        if (!link || link->stationName.empty()) {
            logger.bskError("vizInterface: location link needs a station name.");
        }
        const int state = link->dataNodeInMsgs.empty() ? link->state : dataActivity(link->dataNodeInMsgs);
        if (state < 0 || state > 3) {
            logger.bskLog(BSK_ERROR, "vizInterface: invalid location link state %d.", state);
        }
        // Each frame stands alone for seeking and late joins. Idle costs no bytes.
        if (state == 0 || mode == -1) {
            continue;
        }
        auto* active = output.add_locationlinks();
        active->set_stationname(link->stationName);
        active->set_state(state);
        const auto& color = state == 1 ? link->downlinkColor : state == 2 ? link->uplinkColor : link->duplexColor;
        if (!color.empty()) {
            if (color.size() != 4) {
                logger.bskError("vizInterface: location link colors need four RGBA channels.");
            }
            active->set_color(rgbaBytes(color, logger));
        }
    }
}

bool sameOutline(const VizModelOutlineMsgPayload& a, const VizModelOutlineMsgPayload& b)
{
    return a.width == b.width && a.blinkHz == b.blinkHz && a.useSpriteEdge == b.useSpriteEdge &&
           std::equal(std::begin(a.color), std::end(a.color), b.color);
}

void writeModelOutline(vizProtobufferMessage::VizMessage::ModelOutline& output,
                       const VizModelOutlineMsgPayload& outline,
                       BSKLogger& logger)
{
    if (!std::isfinite(outline.width) || outline.width < 0.0 || outline.width > 8.0) {
        logger.bskLog(BSK_ERROR, "vizInterface: model outline width must be in [0, 8] pixels.");
    }
    if (!std::isfinite(outline.blinkHz) || outline.blinkHz < 0.0) {
        logger.bskLog(BSK_ERROR, "vizInterface: model outline blink rate must be finite and nonnegative.");
    }
    if (outline.useSpriteEdge != 0 && outline.useSpriteEdge != 1) {
        logger.bskLog(BSK_ERROR, "vizInterface: model outline useSpriteEdge must be 0 or 1.");
    }
    output.set_color(rgbaBytes(outline.color, logger));
    output.set_width(outline.width);
    output.set_blinkhz(outline.blinkHz);
    output.set_usespriteedge(outline.useSpriteEdge != 0);
}

void validateSpriteSize(int size, int inherit, BSKLogger& logger)
{
    if (size != inherit && (size < 1 || size > 20)) {
        logger.bskLog(
            BSK_ERROR, "vizInterface: Invalid spacecraftSpriteSize %d. Use 1 to 20 or %d to inherit.", size, inherit);
    }
}

void writeSpriteStyle(vizProtobufferMessage::VizMessage::SpriteStyle& output,
                      const VizSpriteStyleMsgPayload& style,
                      BSKLogger& logger)
{
    for (double value : { style.edgeWidth, style.fillBlinkHz, style.edgeBlinkHz }) {
        if (!std::isfinite(value) || value < 0.0) {
            logger.bskLog(BSK_ERROR, "vizInterface: sprite width and blink rates must be finite and nonnegative.");
        }
    }
    validateSpriteSize(style.size, 0, logger);
    output.set_size(style.size);
    output.set_fillcolor(rgbaBytes(style.fillColor, logger));
    output.set_edgecolor(rgbaBytes(style.edgeColor, logger));
    output.set_edgewidth(style.edgeWidth);
    output.set_fillblinkhz(style.fillBlinkHz);
    output.set_edgeblinkhz(style.edgeBlinkHz);
}

void validateCameraSettings(const VizSettings& settings, BSKLogger& logger)
{
    validateSpriteSize(settings.spacecraftSpriteSize, -1, logger);
    const auto& point = settings.mainCameraTrackingPoint;
    if (!point.empty() && point != "B" && point != "C") {
        logger.bskLog(BSK_ERROR, "vizInterface: mainCameraTrackingPoint must be \"B\", \"C\" or empty.");
    }
    if (settings.showCenterOfMass < -1 || settings.showCenterOfMass > 1) {
        logger.bskLog(BSK_ERROR, "vizInterface: showCenterOfMass must be -1, 0 or 1.");
    }
    const int limit = settings.heliocentricShadowLimit;
    if (limit != -1 && limit != 0 && limit != 1 && limit != 4 && limit != 10 && limit != 16 && limit != 32) {
        logger.bskLog(
            BSK_ERROR, "vizInterface: Invalid heliocentricShadowLimit %d. Use -1, 0, 1, 4, 10, 16 or 32.", limit);
    }
    const int quality = settings.spacecraftReflectionQuality;
    if (quality < -1 || quality > 3) {
        logger.bskLog(BSK_ERROR,
                      "vizInterface: Invalid spacecraftReflectionQuality %d. Use -1 (saved preference), "
                      "0 (Off), 1 (Low), 2 (Medium) or 3 (High).",
                      quality);
    }
    const double glow = settings.planetshineMultiplier;
    if (glow != -1.0 && (!std::isfinite(glow) || glow < 0.0 || glow > 2.0)) {
        logger.bskLog(BSK_ERROR,
                      "vizInterface: Invalid planetshineMultiplier %.17g. Use -1 (saved preference) "
                      "or a finite value from 0 (off) to 2 (double).",
                      glow);
    }
}

bool imageDue(const CameraConfigMsgPayload& camera, uint64_t currentSimNanos)
{
    return camera.isOn == 1 && camera.renderRate > 0 && currentSimNanos % camera.renderRate == 0;
}

// Preserve the message address, subscriptions and any redirected storage.
template<typename Payload>
void clearOutput(Message<Payload>& output, int64_t moduleID)
{
    MsgHeader* header = nullptr;
    auto* payload = output.getMsgPointers(&header);
    if (!header->isWritten || header->moduleID != moduleID) {
        return; // Another author may have written to a shared gateway.
    }
    *payload = {};
    header->isWritten = 0;
    header->timeWritten = 0; // [ns]
    header->moduleID = 0;
}

// Keep the publication flag set until the next Vizard frame consumes it.
template<typename Payload>
bool updateMessageStatus(ReadFunctor<Payload>& reader, MsgCurrStatus& status)
{
    if (!reader.isWritten()) {
        return false;
    }
    const uint64_t written = reader.timeWritten(); // [ns]
    if (!hasMessageTimeChanged(written, status.lastTimeTag, status.hasRead)) {
        return false;
    }
    status.lastTimeTag = written;
    status.hasRead = true;
    status.dataFresh = true;
    return true;
}

/*! Scoped owner for an initialized ZeroMQ message. */
class ZmqMessage
{
  public:
    ZmqMessage()
        : initialized(zmq_msg_init(&this->message) == 0)
    {
    }

    ~ZmqMessage()
    {
        if (this->initialized) {
            zmq_msg_close(&this->message);
        }
    }

    ZmqMessage(const ZmqMessage&) = delete;
    ZmqMessage& operator=(const ZmqMessage&) = delete;

    bool isInitialized() const { return this->initialized; }
    void* data() { return zmq_msg_data(&this->message); }
    size_t size() const { return zmq_msg_size(&this->message); }
    std::string_view text() { return { static_cast<const char*>(this->data()), this->size() }; }
    bool hasMore() const { return zmq_msg_more(&this->message) != 0; }
    zmq_msg_t* get() { return &this->message; }

  private:
    zmq_msg_t message;
    bool initialized;
};

} // namespace

/*! VizInterface Constructor
 */
VizInterface::VizInterface()
{
    this->saveFile = false;
    this->liveStream = false;
    this->broadcastStream = false;
    this->noDisplay = false;
    this->FrameNumber = -1;

    this->broadcastSettingsSendDelay = 2; // real-time seconds

    this->reqComProtocol = "tcp";
    this->reqComAddress = "0.0.0.0";
    this->reqPortNumber = "5556";

    this->pubComProtocol = "tcp";
    this->pubComAddress = "0.0.0.0";
    this->pubPortNumber = "5570";

    return;
}

/*! VizInterface Destructor
 */
VizInterface::~VizInterface()
{
    this->closeConnection();
    for (size_t c = 0; c < this->bskImagePtrs.size(); c++) {
        free(this->bskImagePtrs.at(c));
        this->bskImagePtrs.at(c) = NULL;
    }

    return;
}

void VizInterface::closeConnection()
{
    if (this->context && this->outputStream.is_open()) {
        this->outputStream.close();
    }
    if (this->disconnectMonitor) {
        zmq_socket_monitor(this->requesterSocket, nullptr, 0);
        zmq_close(this->disconnectMonitor);
        this->disconnectMonitor = nullptr;
    }
    if (this->requesterSocket) {
        zmq_close(this->requesterSocket);
        this->requesterSocket = nullptr;
    }
    if (this->publisherSocket) {
        zmq_close(this->publisherSocket);
        this->publisherSocket = nullptr;
    }
    if (this->context) {
        while (zmq_ctx_term(this->context) == -1 && zmq_errno() == EINTR) {
            // Finish releasing the bound port even if a signal interrupted shutdown.
        }
        this->context = nullptr;
    }
    this->connectionPending = false;
    this->pendingSceneChanges.Clear();
    this->requestDeadline = Clock::time_point::max();
    this->communicationDeadline = Clock::time_point::max();
}

void VizInterface::setCommunicationDeadline(int timeoutMs)
{
    if (timeoutMs < -1) {
        bskLogger.bskError("Vizard communication deadline must be >= -1 ms.");
    }
    this->communicationDeadline =
        timeoutMs == -1 ? Clock::time_point::max() : Clock::now() + std::chrono::milliseconds(timeoutMs);
}

void VizInterface::requestError(const char* reason)
{
    bskLogger.bskError("Vizard %s at %s: %s", this->requestName.c_str(), this->requestEndpoint.c_str(), reason);
}

// Bound all parts of a request by the same monotonic deadline, including both startup pings.
bool VizInterface::pollSocket(short events, int timeoutMs)
{
    const auto deadline = std::min(this->requestDeadline, this->communicationDeadline);
    if (deadline != Clock::time_point::max()) {
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
        if (remaining.count() <= 0) {
            return false;
        }
        if (timeoutMs < 0 || remaining.count() < timeoutMs) {
            timeoutMs = static_cast<int>(remaining.count());
        }
    }
    // Startup has a deadline. Once acknowledged, a live viewer may pause indefinitely while connected.
    const bool watchDisconnect = this->disconnectMonitor && this->startupFramesSent > 0;
    zmq_pollitem_t items[] = { { this->requesterSocket, 0, events, 0 }, { this->disconnectMonitor, 0, ZMQ_POLLIN, 0 } };
    const int ready = zmq_poll(items, watchDisconnect ? 2 : 1, timeoutMs);
    if (ready < 0) {
        this->requestError(zmq_strerror(zmq_errno()));
    }
    if (items[1].revents & ZMQ_POLLIN) {
        // Only disconnect events are subscribed. The error path closes the monitor and its queued event.
        this->requestError("Vizard disconnected");
    }
    return (items[0].revents & events) != 0;
}

void VizInterface::sendRequest(const std::string& name, const std::string* data)
{
    this->requestName = name;
    if (this->startupFramesSent > 0 && this->noDisplay) {
        this->requestDeadline = Clock::now() + std::chrono::milliseconds(this->headlessTimeoutMs);
    }
    auto send = [this](const char* bytes, size_t size, int flags) {
        if (!this->pollSocket(ZMQ_POLLOUT)) {
            this->requestError("Timed out waiting for Vizard to accept a request");
        }
        if (zmq_send(this->requesterSocket, bytes, size, flags | ZMQ_DONTWAIT) < 0) {
            this->requestError(zmq_strerror(zmq_errno()));
        }
    };
    send(name.data(), name.size(), data ? ZMQ_SNDMORE : 0);
    if (data) {
        // Vizard 2.4 expects two empty delimiters before the scene protobuf.
        send("", 0, ZMQ_SNDMORE);
        send("", 0, ZMQ_SNDMORE);
        send(data->data(), data->size(), 0);
    }
}

int VizInterface::receiveReply(zmq_msg_t* frame)
{
    if (!this->pollSocket(ZMQ_POLLIN)) {
        this->requestError("Timed out waiting for Vizard to reply");
    }
    const int size = zmq_msg_recv(frame, this->requesterSocket, ZMQ_DONTWAIT);
    if (size < 0) {
        this->requestError(zmq_strerror(zmq_errno()));
    }
    return size;
}

void VizInterface::receivePong()
{
    ZmqMessage pong;
    if (!pong.isInitialized()) {
        this->requestError("Could not initialize the Vizard PONG response");
    }
    this->receiveReply(pong.get());
    if (pong.text() != "PONG" || pong.hasMore()) {
        this->requestError("Invalid Vizard reply. Expected a single PONG frame");
    }
}

bool VizInterface::waitForConnection(int timeoutMs)
try {
    if (!this->requesterSocket || timeoutMs < -1) {
        bskLogger.bskError("waitForConnection requires a two-way socket initialized by Reset and a timeout >= -1 ms.");
    }
    if (!this->connectionPending) {
        return true;
    }
    if (!this->pollSocket(ZMQ_POLLIN, timeoutMs)) {
        if (Clock::now() >= this->requestDeadline) {
            this->requestError("Timed out waiting for Vizard PONG");
        }
        return false; // A short caller poll leaves the queued request intact.
    }
    this->receivePong();
    if (this->liveStream) {
        // Ignore early connection attempts, but arm the monitor before the first scene can be acknowledged.
        constexpr const char* endpoint = "inproc://vizard-disconnect";
        this->disconnectMonitor = zmq_socket(this->context, ZMQ_PAIR);
        if (!this->disconnectMonitor ||
            zmq_socket_monitor(this->requesterSocket, endpoint, ZMQ_EVENT_DISCONNECTED) != 0 ||
            zmq_connect(this->disconnectMonitor, endpoint) != 0) {
            bskLogger.bskError(
                "Could not monitor Vizard at %s: %s", this->requestEndpoint.c_str(), zmq_strerror(zmq_errno()));
        }
    }
    this->sendRequest("PING");
    this->connectionPending = false;
    return true;
} catch (...) {
    this->closeConnection();
    throw;
}

void VizInterface::openConnections()
{
    if (!this->broadcastStream && !this->liveStream && !this->noDisplay) {
        return;
    }
    this->requestEndpoint = this->reqComProtocol + "://" + this->reqComAddress + ":" + this->reqPortNumber;
    this->broadcastEndpoint = this->pubComProtocol + "://" + this->pubComAddress + ":" + this->pubPortNumber;
    this->context = zmq_ctx_new();
    if (!this->context) {
        bskLogger.bskError(
            "Could not create Vizard context for %s: %s",
            (this->liveStream || this->noDisplay ? this->requestEndpoint : this->broadcastEndpoint).c_str(),
            zmq_strerror(zmq_errno()));
    }
    const int linger = 0; // [ms] Discard unsent frames on cancellation.
    if (this->broadcastStream) {
        this->publisherSocket = zmq_socket(this->context, ZMQ_PUB);
        if (!this->publisherSocket || zmq_setsockopt(this->publisherSocket, ZMQ_LINGER, &linger, sizeof(linger)) != 0 ||
            zmq_bind(this->publisherSocket, this->broadcastEndpoint.c_str()) != 0) {
            bskLogger.bskError("Could not bind Vizard publisher at %s: %s",
                               this->broadcastEndpoint.c_str(),
                               zmq_strerror(zmq_errno()));
        }
        bskLogger.bskLog(BSK_INFORMATION, "Broadcasting at %s", this->broadcastEndpoint.c_str());
    }
    if (this->liveStream || this->noDisplay) {
        this->requestDeadline = Clock::now() + std::chrono::milliseconds(this->startupTimeoutMs);
        this->requesterSocket = zmq_socket(this->context, ZMQ_REQ);
        const int reconnect = 25; // [ms] Leave room for a late bind within Vizard 2.4's 500 ms startup window.
        if (!this->requesterSocket || zmq_setsockopt(this->requesterSocket, ZMQ_LINGER, &linger, sizeof(linger)) != 0 ||
            zmq_setsockopt(this->requesterSocket, ZMQ_RECONNECT_IVL, &reconnect, sizeof(reconnect)) != 0 ||
            zmq_connect(this->requesterSocket, this->requestEndpoint.c_str()) != 0) {
            bskLogger.bskError(
                "Could not connect to Vizard at %s: %s", this->requestEndpoint.c_str(), zmq_strerror(zmq_errno()));
        }
        bskLogger.bskLog(BSK_INFORMATION, "Waiting for Vizard at %s", this->requestEndpoint.c_str());
        this->sendRequest("PING");
        this->connectionPending = true;
        if (!this->deferConnection && !this->waitForConnection(-1)) {
            this->requestError("Timed out waiting for Vizard PONG");
        }
    }
}

void VizInterface::openRecording()
{
    this->outputStream.open(this->protoFilename, std::ios::out | std::ios::binary);
    if (!this->outputStream.is_open()) {
        bskLogger.bskError("VizInterface: Unable to open file %s for writing.", this->protoFilename.c_str());
    }
    bskLogger.bskLog(BSK_INFORMATION, "VizInterface: Writing data to %s", this->protoFilename.c_str());
}

/*! @brief Prepare a new Vizard session and clear the previous outputs.
 *  @param CurrentSimNanos Current simulation time [ns].
 */
void VizInterface::Reset(uint64_t CurrentSimNanos [[maybe_unused]])
try {
    validateCameraSettings(this->settings, this->bskLogger);
    if (this->context) {
        this->closeConnection();
    }
    if (this->outputStream.is_open()) {
        this->outputStream.close();
    }
    this->outputStream.clear();
    clearOutput(this->userInputMsg, this->moduleID);
    for (size_t index = 0; index < this->ownedOpnavImageOutMsgs.size(); ++index) {
        clearOutput(*this->ownedOpnavImageOutMsgs[index], this->moduleID);
        std::free(this->bskImagePtrs[index]);
        this->bskImagePtrs[index] = nullptr;
    }
    if ((this->liveStream || this->noDisplay) && this->startupTimeoutMs <= 0) {
        bskLogger.bskError("vizInterface: startupTimeoutMs must be positive.");
    }
    if (this->noDisplay && (this->liveStream || this->cameraConfInMsgs.empty() || this->headlessTimeoutMs <= 0)) {
        bskLogger.bskError("vizInterface: noDisplay requires a registered camera, liveStream off "
                           "and a positive headlessTimeoutMs.");
    }
    if (this->cameraConfInMsgs.size() != this->cameraConfigBuffers.size() ||
        this->cameraConfInMsgs.size() != this->opnavImageOutMsgs.size()) {
        bskLogger.bskError("vizInterface: register each camera using addCamMsgToModule.");
    }

    this->spriteStates.clear();
    this->spriteStates.reserve(this->scData.size());
    std::vector<VizSpacecraftData>::iterator scIt;
    for (scIt = this->scData.begin(); scIt != this->scData.end(); scIt++) {
        scIt->spriteStyleSent = false;
        scIt->modelOutlineSent = false;
        /* Check spacecraft input message */
        if (scIt->scStateInMsg.isLinked()) {
            scIt->scStateInMsgStatus = {};
        } else {
            bskLogger.bskError("vizInterface: spacecraft msg not linked.");
        }

        /* Check CSS data input messages */
        {
            MsgCurrStatus cssStatus;
            scIt->cssConfLogInMsgStatus.clear();
            scIt->cssInMessage.clear();
            for (size_t idx = 0; idx < (size_t)scIt->cssInMsgs.size(); idx++) {
                if (!scIt->cssInMsgs.at(idx).isLinked()) {
                    bskLogger.bskError("vizInterface: CSS(%zu) msg not linked.", idx);
                }
                scIt->cssConfLogInMsgStatus.push_back(cssStatus);
                CSSConfigLogMsgPayload logMsg = {};
                scIt->cssInMessage.push_back(logMsg);
            }
        }

        /* Check RW input message */
        {
            MsgCurrStatus rwStatus;
            scIt->rwInMsgStatus.clear();
            scIt->rwInMessage.clear();
            for (size_t idx = 0; idx < (size_t)scIt->rwInMsgs.size(); idx++) {
                if (!scIt->rwInMsgs.at(idx).isLinked()) {
                    bskLogger.bskError("vizInterface: RW(%zu) msg not linked.", idx);
                }
                scIt->rwInMsgStatus.push_back(rwStatus);
                RWConfigLogMsgPayload logMsg = {};
                scIt->rwInMessage.push_back(logMsg);
            }
        }

        /* Check Thr input message */
        {
            MsgCurrStatus thrStatus;
            scIt->thrMsgStatus.clear();
            scIt->thrOutputMessage.clear();
            for (size_t thrCounter = 0; thrCounter < scIt->thrInMsgs.size(); thrCounter++) {
                if (scIt->thrInMsgs.at(thrCounter).isLinked()) {
                    scIt->thrMsgStatus.push_back(thrStatus);
                    THROutputMsgPayload logMsg = {};
                    scIt->thrOutputMessage.push_back(logMsg);
                } else {
                    bskLogger.bskError("vizInterface: TH(%zu) msg requested but not found.", thrCounter);
                }
            }
            if (scIt->thrInfo.size() != scIt->thrInMsgs.size()) {
                bskLogger.bskError("vizInterface: thrInfo vector (%d) must be the same size as thrInMsgs (%d)",
                                   (int)scIt->thrInfo.size(),
                                   (int)scIt->thrInMsgs.size());
            }
        }
    }

    for (size_t index = 0; index < this->cameraConfInMsgs.size(); ++index) {
        if (this->noDisplay && !this->cameraConfInMsgs[index].isLinked()) {
            bskLogger.bskError("vizInterface: noDisplay camera %zu is not linked.", index);
        }
        this->cameraConfMsgStatus[index] = {};
        this->cameraConfigBuffers[index] = {};
        this->cameraConfigBuffers[index].cameraID = -1;
    }

    /* Check Spice input message */
    {
        MsgCurrStatus spiceStatus;
        spiceStatus.dataFresh = true; // this ensures that default planet states are also used
        this->spiceInMsgStatus.clear();
        this->spiceMessage.clear();
        for (long unsigned int c = 0; c < this->gravBodyInformation.size(); c++) {
            /* set default zero translation and rotation states */
            SpicePlanetStateMsgPayload logMsg = {};
            m33SetIdentity(logMsg.J20002Pfix);
            const std::string& planetName = this->gravBodyInformation.at(c).bodyName;
            if (planetName.size() >= sizeof(logMsg.PlanetName)) {
                bskLogger.bskError("vizInterface: celestial body name is %zu characters, but the default SPICE "
                                   "payload name supports at most %zu characters.",
                                   planetName.size(),
                                   sizeof(logMsg.PlanetName) - 1);
            }
            std::snprintf(logMsg.PlanetName, sizeof(logMsg.PlanetName), "%s", planetName.c_str());

            this->spiceInMsgStatus.push_back(spiceStatus);
            this->spiceMessage.push_back(logMsg);
        }
    }

    this->FrameNumber = -1;
    this->startupFramesSent = 0;
    this->lastSettingsSendTime.reset();
    this->settings.dataFresh = true; // reset flag to transmit Vizard settings
    this->broadcastLocations.clear();
    this->broadcastMaps.clear();

    this->epochMsgBuffer.year = EPOCH_YEAR;
    this->epochMsgBuffer.month = EPOCH_MONTH;
    this->epochMsgBuffer.day = EPOCH_DAY;
    this->epochMsgBuffer.hours = EPOCH_HOUR;
    this->epochMsgBuffer.minutes = EPOCH_MIN;
    this->epochMsgBuffer.seconds = EPOCH_SEC;
    this->epochMsgStatus = {};
    this->epochMsgStatus.dataFresh = true;

    // Keep any previous recording until the first scene is ready to write.
    this->openConnections();
} catch (...) {
    this->closeConnection();
    throw;
}

/*! A method in which the module reads the content of all available bsk messages
 */
void VizInterface::ReadBSKMessages()
{
    std::vector<VizSpacecraftData>::iterator scIt;

    for (scIt = this->scData.begin(); scIt != this->scData.end(); scIt++) {
        /* Read BSK spacecraft state msg */
        if (scIt->scStateInMsg.isLinked()) {
            updateMessageStatus(scIt->scStateInMsg, scIt->scStateInMsgStatus);
            scIt->scStateMsgBuffer = scIt->scStateInMsg();
        }

        /* Read BSK RW constellation msg */
        {
            for (size_t idx = 0; idx < (size_t)scIt->rwInMsgs.size(); idx++) {
                if (scIt->rwInMsgs[idx].isLinked() &&
                    updateMessageStatus(scIt->rwInMsgs[idx], scIt->rwInMsgStatus[idx])) {
                    scIt->rwInMessage[idx] = scIt->rwInMsgs[idx]();
                }
            }
        }

        /* Read incoming Thruster constellation msg */
        {
            for (size_t idx = 0; idx < (size_t)scIt->thrInMsgs.size(); idx++) {
                if (scIt->thrInMsgs[idx].isLinked() &&
                    updateMessageStatus(scIt->thrInMsgs[idx], scIt->thrMsgStatus[idx])) {
                    scIt->thrOutputMessage[idx] = scIt->thrInMsgs[idx]();
                }
            }
        }

        /* Read CSS constellation log msg */
        {
            for (size_t idx = 0; idx < (size_t)scIt->cssInMsgs.size(); idx++) {
                if (scIt->cssInMsgs[idx].isLinked() &&
                    updateMessageStatus(scIt->cssInMsgs[idx], scIt->cssConfLogInMsgStatus[idx])) {
                    scIt->cssInMessage[idx] = scIt->cssInMsgs[idx]();
                }
            }
        }

        /* read in true trajectory line color if connected */
        if (scIt->trueTrajectoryLineColorInMsg.isLinked()) {
            if (scIt->trueTrajectoryLineColorInMsg.isWritten()) {
                ColorMsgPayload colorMsg;
                colorMsg = scIt->trueTrajectoryLineColorInMsg();
                scIt->trueTrajectoryLineColor.clear();
                for (int i = 0; i < 4; i++) {
                    scIt->trueTrajectoryLineColor.push_back(colorMsg.colorRGBA[i]);
                }
            }
        }

        /* read in generic sensor cmd value */
        {
            for (size_t idx = 0; idx < (size_t)scIt->genericSensorList.size(); idx++) {
                if (scIt->genericSensorList[idx]->genericSensorCmdInMsg.isLinked()) {
                    DeviceCmdMsgPayload deviceCmdMsgBuffer;
                    deviceCmdMsgBuffer = scIt->genericSensorList[idx]->genericSensorCmdInMsg();
                    if (scIt->genericSensorList[idx]->genericSensorCmdInMsg.isWritten()) {
                        scIt->genericSensorList[idx]->genericSensorCmd = deviceCmdMsgBuffer.deviceCmd;
                    }
                }
            }
        }

        /* read in light on/off cmd value */
        {
            for (size_t idx = 0; idx < (size_t)scIt->lightList.size(); idx++) {
                if (scIt->lightList[idx]->onOffCmdInMsg.isLinked()) {
                    DeviceCmdMsgPayload onOffCmdMsgBuffer;
                    onOffCmdMsgBuffer = scIt->lightList[idx]->onOffCmdInMsg();
                    if (scIt->lightList[idx]->onOffCmdInMsg.isWritten()) {
                        scIt->lightList[idx]->lightOn = (int)onOffCmdMsgBuffer.deviceCmd;
                    }
                }
            }
        }

        /* read in transceiver state values */
        for (auto* transceiver : scIt->transceiverList) {
            if (!transceiver->transceiverStateInMsgs.empty()) {
                transceiver->transceiverState = dataActivity(transceiver->transceiverStateInMsgs);
            }
        }

        /* read in generic storage state values */
        {
            for (size_t idx = 0; idx < (size_t)scIt->genericStorageList.size(); idx++) {
                /* read in battery device state */
                if (scIt->genericStorageList[idx]->batteryStateInMsg.isLinked()) {
                    PowerStorageStatusMsgPayload deviceStateMsgBuffer;
                    deviceStateMsgBuffer = scIt->genericStorageList[idx]->batteryStateInMsg();
                    if (scIt->genericStorageList[idx]->batteryStateInMsg.isWritten()) {
                        scIt->genericStorageList[idx]->currentValue = deviceStateMsgBuffer.storageLevel;
                        scIt->genericStorageList[idx]->maxValue = deviceStateMsgBuffer.storageCapacity;
                    }
                }
                /* read in data storage device state */
                if (scIt->genericStorageList[idx]->dataStorageStateInMsg.isLinked()) {
                    DataStorageStatusMsgPayload deviceStateMsgBuffer;
                    deviceStateMsgBuffer = scIt->genericStorageList[idx]->dataStorageStateInMsg();
                    if (scIt->genericStorageList[idx]->dataStorageStateInMsg.isWritten()) {
                        scIt->genericStorageList[idx]->currentValue = deviceStateMsgBuffer.storageLevel;
                        scIt->genericStorageList[idx]->maxValue = deviceStateMsgBuffer.storageCapacity;
                    }
                }
                /* read in fuel tank device state */
                if (scIt->genericStorageList[idx]->fuelTankStateInMsg.isLinked()) {
                    FuelTankMsgPayload deviceStateMsgBuffer;
                    deviceStateMsgBuffer = scIt->genericStorageList[idx]->fuelTankStateInMsg();
                    if (scIt->genericStorageList[idx]->fuelTankStateInMsg.isWritten()) {
                        scIt->genericStorageList[idx]->currentValue = deviceStateMsgBuffer.fuelMass;
                        scIt->genericStorageList[idx]->maxValue = deviceStateMsgBuffer.maxFuelMass;
                    }
                }
            }
        }

        /* read in MSM charge values */
        {
            /* read in MSM charge states */
            if (scIt->msmInfo.msmChargeInMsg.isLinked()) {
                if (scIt->msmInfo.msmChargeInMsg.isWritten()) {
                    ChargeMsmMsgPayload msmChargeMsgBuffer;
                    msmChargeMsgBuffer = scIt->msmInfo.msmChargeInMsg();
                    if ((size_t)msmChargeMsgBuffer.q.size() == scIt->msmInfo.msmList.size()) {
                        for (size_t idx = 0; idx < (size_t)scIt->msmInfo.msmList.size(); idx++) {
                            scIt->msmInfo.msmList[idx]->currentValue =
                                msmChargeMsgBuffer.q[static_cast<Eigen::Index>(idx)];
                        }
                    } else {
                        bskLogger.bskError("vizInterface: the number of charged in MSM message and the number of msm "
                                           "vizInterface spheres must be the same.");
                    }
                }
            }
        }

    } /* end of scIt loop */

    /*! Read incoming camera config msg */
    for (size_t camCounter = 0; camCounter < this->cameraConfInMsgs.size(); camCounter++) {
        if (this->cameraConfInMsgs[camCounter].isLinked() && this->cameraConfInMsgs[camCounter].isWritten()) {
            updateMessageStatus(this->cameraConfInMsgs[camCounter], this->cameraConfMsgStatus[camCounter]);
            this->cameraConfigBuffers[camCounter] = this->cameraConfInMsgs[camCounter]();
        }
    }

    /*! Read incoming epoch msg */
    if (this->epochInMsg.isLinked() && updateMessageStatus(this->epochInMsg, this->epochMsgStatus)) {
        this->epochMsgBuffer = this->epochInMsg();
    }

    /*! Read BSK Spice constellation msg */
    {
        for (size_t i = 0; i < this->spiceInMsgs.size(); i++) {
            if (this->spiceInMsgs.at(i).isLinked() &&
                updateMessageStatus(this->spiceInMsgs.at(i), this->spiceInMsgStatus[i])) {
                this->spiceMessage[i] = this->spiceInMsgs.at(i)();
            }
        }
    }

    return;
}

// Vizard identifies devices by list position. Skipping an unwritten input
// would silently assign later readings to a different mount.
void VizInterface::validateSceneInputs()
{
    for (const auto& craft : this->scData) {
        if (!craft.scStateInMsgStatus.hasRead) {
            this->bskLogger.bskError(
                "vizInterface: spacecraft %s has no state. Publish it before the first visualization frame.",
                craft.spacecraftName.c_str());
        }
        const auto check = [&](const std::vector<MsgCurrStatus>& inputs, const char* device) {
            for (size_t i = 0; i < inputs.size(); ++i) {
                if (!inputs[i].hasRead) {
                    this->bskLogger.bskError("vizInterface: %s %zu on spacecraft %s has no data. "
                                             "Publish it before the first visualization frame.",
                                             device,
                                             i,
                                             craft.spacecraftName.c_str());
                }
            }
        };
        check(craft.rwInMsgStatus, "reaction wheel");
        check(craft.thrMsgStatus, "thruster");
        check(craft.cssConfLogInMsgStatus, "coarse sun sensor");
    }
}

/*! @brief Send changed styles and complete snapshots for headless camera exposures.
 *  @param index Spacecraft index in the current scene.
 *  @param output Outgoing spacecraft sample.
 *  @param snapshot Include an unchanged style when the viewer may have skipped samples.
 */
void VizInterface::writeSpriteUpdate(size_t index, vizProtobufferMessage::VizMessage::Spacecraft& output, bool snapshot)
{
    auto& craft = this->scData[index];
    const auto& sprite = craft.spacecraftSprite;
    if (index == this->spriteStates.size()) {
        // The first transmitted frame can include edits made after Reset.
        this->spriteStates.push_back({ sprite, std::nullopt });
    }
    auto& state = this->spriteStates[index];
    const bool dynamic = craft.spriteStyleInMsg.isLinked() && craft.spriteStyleInMsg.isWritten();
    VizSpriteStyleMsgPayload style{};
    if (dynamic || craft.hasSpriteStyle) {
        state.lastPlain.reset();
        style = dynamic ? craft.spriteStyleInMsg() : craft.spriteStyle;
    } else if (!craft.spriteStyleSent && sprite == state.initial) {
        return; // Unchanged legacy sprites never need a style payload.
    } else if (state.lastPlain == sprite) {
        if (!snapshot) {
            return;
        }
        style = craft.lastSpriteStyle;
    } else {
        // Missing styles inherit in Vizard. Replace a previous style with a
        // steady fill and remember it for subsequent setups and late joins.
        style = plainSpriteStyle(sprite, this->bskLogger);
        state.lastPlain = sprite;
    }
    if (!craft.spriteStyleSent || snapshot || !sameStyle(style, craft.lastSpriteStyle)) {
        writeSpriteStyle(*output.mutable_spritestyle(), style, this->bskLogger);
        craft.lastSpriteStyle = style;
        craft.spriteStyleSent = true;
    }
}

// Ordinary frames keep all device slots and readings. Complete only setup frames.
void VizInterface::addSceneSetup(vizProtobufferMessage::VizMessage& frame)
{
    for (size_t iCraft = 0; iCraft < this->scData.size(); ++iCraft) {
        const auto& craft = this->scData[iCraft];
        auto* scp = frame.mutable_spacecraft(static_cast<int>(iCraft));
        scp->set_parentspacecraftname(craft.parentSpacecraftName);
        scp->set_spacecraftsprite(this->spriteStates.at(iCraft).initial);
        scp->set_modeldictionarykey(craft.modelDictionaryKey);
        scp->set_logotexture(craft.logoTexture);

        if (craft.spriteStyleSent && !scp->has_spritestyle()) {
            writeSpriteStyle(*scp->mutable_spritestyle(), craft.lastSpriteStyle, this->bskLogger);
        }
        if (craft.modelOutlineSent && !scp->has_modeloutline()) {
            writeModelOutline(*scp->mutable_modeloutline(), craft.lastModelOutline, this->bskLogger);
        }

        for (size_t idx = 0; idx < craft.rwInMsgs.size(); idx++) {
            auto* rwheel = scp->mutable_reactionwheels(static_cast<int>(idx));
            rwheel->set_maxspeed(craft.rwInMessage[idx].Omega_max);
            rwheel->set_maxtorque(craft.rwInMessage[idx].u_max);
            for (int i = 0; i < 3; i++) {
                rwheel->add_position(craft.rwInMessage[idx].rWB_B[i]);
                rwheel->add_spinaxisvector(craft.rwInMessage[idx].gsHat_B[i]);
            }
        }
        for (size_t idx = 0; idx < craft.thrInMsgs.size(); idx++) {
            auto* thr = scp->mutable_thrusters(static_cast<int>(idx));
            thr->set_maxthrust(craft.thrOutputMessage[idx].maxThrust);
            thr->set_thrustertag(craft.thrInfo[idx].thrTag);
            for (int i = 0; i < 3; i++) {
                thr->add_position(craft.thrOutputMessage[idx].thrusterLocation[i] - craft.thrInfo[idx].thrOffset[i]);
                thr->add_thrustvector(craft.thrOutputMessage[idx].thrusterDirection[i]);
            }
        }
        for (size_t idx = 0; idx < craft.cssInMsgs.size(); idx++) {
            auto* css = scp->mutable_css(static_cast<int>(idx));
            for (int j = 0; j < 3; j++) {
                css->add_normalvector(craft.cssInMessage[idx].nHat_B[j]);
                css->add_position(craft.cssInMessage[idx].r_B[j]);
            }
            css->set_maxmsmt(craft.cssInMessage[idx].maxSignal);
            css->set_minmsmt(craft.cssInMessage[idx].minSignal);
            css->set_cssgroupid(craft.cssInMessage[idx].CSSGroupID);
            css->set_fieldofview(craft.cssInMessage[idx].fov * 2 * R2D); /* must be edge to edge fov in degrees */
        }
        for (size_t idx = 0; idx < craft.genericSensorList.size(); idx++) {
            auto* gs = scp->mutable_genericsensors(static_cast<int>(idx));
            for (int j = 0; j < 3; j++) {
                gs->add_position(craft.genericSensorList[idx]->r_SB_B[j]);
                gs->add_normalvector(craft.genericSensorList[idx]->normalVector[j]);
            }
            for (uint64_t j = 0; j < craft.genericSensorList[idx]->fieldOfView.size(); j++) {
                gs->add_fieldofview(craft.genericSensorList[idx]->fieldOfView[j] * R2D);
            }
            gs->set_size(craft.genericSensorList[idx]->size);
            for (uint64_t j = 0; j < craft.genericSensorList[idx]->color.size(); j++) {
                gs->add_color(craft.genericSensorList[idx]->color[j]);
            }
        }
        for (size_t idx = 0; idx < craft.transceiverList.size(); idx++) {
            auto* tr = scp->mutable_transceivers(static_cast<int>(idx));
            for (int j = 0; j < 3; j++) {
                tr->add_position(craft.transceiverList[idx]->r_SB_B[j]);
                tr->add_normalvector(craft.transceiverList[idx]->normalVector[j]);
            }
            tr->set_fieldofview(craft.transceiverList[idx]->fieldOfView * R2D);
            tr->set_label(craft.transceiverList[idx]->label);
            for (uint64_t j = 0; j < craft.transceiverList[idx]->color.size(); j++) {
                tr->add_color(craft.transceiverList[idx]->color[j]);
            }
        }
        for (size_t idx = 0; idx < craft.genericStorageList.size(); idx++) {
            auto* gsd = scp->mutable_storagedevices(static_cast<int>(idx));
            gsd->set_label(craft.genericStorageList[idx]->label);
            gsd->set_units(craft.genericStorageList[idx]->units);
            for (uint64_t j = 0; j < craft.genericStorageList[idx]->color.size(); j++) {
                gsd->add_color(craft.genericStorageList[idx]->color[j]);
            }
            for (uint64_t j = 0; j < craft.genericStorageList[idx]->thresholds.size(); j++) {
                gsd->add_thresholds(craft.genericStorageList[idx]->thresholds[j]);
            }
        }
        for (size_t idx = 0; idx < craft.lightList.size(); idx++) {
            auto* ld = scp->mutable_lights(static_cast<int>(idx));
            ld->set_label(craft.lightList[idx]->label);
            for (uint64_t j = 0; j < 3; j++) {
                ld->add_position(craft.lightList[idx]->position[j]);
                ld->add_normalvector(craft.lightList[idx]->normalVector[j]);
            }
            ld->set_fieldofview(craft.lightList[idx]->fieldOfView * R2D);
            ld->set_range(craft.lightList[idx]->range);
            ld->set_intensity(craft.lightList[idx]->intensity);
            ld->set_showlightmarker(craft.lightList[idx]->showLightMarker);
            ld->set_markerdiameter(craft.lightList[idx]->markerDiameter);
            for (uint64_t j = 0; j < craft.lightList[idx]->color.size(); j++) {
                ld->add_color(craft.lightList[idx]->color[j]);
            }
            ld->set_gammasaturation(craft.lightList[idx]->gammaSaturation);
            ld->set_showlensflare(craft.lightList[idx]->showLensFlare);
            ld->set_lensflarebrightness(craft.lightList[idx]->lensFlareBrightness);
            ld->set_lensflarefadespeed(craft.lightList[idx]->lensFlareFadeSpeed);
        }
        for (size_t idx = 0; idx < craft.msmInfo.msmList.size(); idx++) {
            auto* msmp = scp->mutable_multishapes(static_cast<int>(idx));
            for (uint64_t j = 0; j < 3; j++) {
                msmp->add_position(craft.msmInfo.msmList[idx]->position[j]);
            }
            writeLegacyRadius(*msmp, craft.msmInfo.msmList[idx]->radius);
            msmp->set_maxvalue(craft.msmInfo.msmList[idx]->maxValue);
            for (uint64_t j = 0; j < craft.msmInfo.msmList[idx]->positiveColor.size(); j++) {
                msmp->add_positivecolor(craft.msmInfo.msmList[idx]->positiveColor[j]);
            }
            for (uint64_t j = 0; j < craft.msmInfo.msmList[idx]->negativeColor.size(); j++) {
                msmp->add_negativecolor(craft.msmInfo.msmList[idx]->negativeColor[j]);
            }
            msmp->set_neutralopacity(craft.msmInfo.msmList[idx]->neutralOpacity);
            msmp->set_shape(craft.msmInfo.msmList[idx]->shape);
            for (int j = 0; j < 3; j++) {
                msmp->add_dimensions(craft.msmInfo.msmList[idx]->dimensions[j]);
            }
            for (int j = 0; j < 3; j++) {
                msmp->add_rotation(craft.msmInfo.msmList[idx]->rotation[j]);
            }
        }
    }

    int bodyIndex = 0;
    for (size_t k = 0; k < this->gravBodyInformation.size(); ++k) {
        if (this->spiceInMsgStatus[k].dataFresh) {
            auto* spice = frame.mutable_celestialbodies(bodyIndex++);
            spice->set_mu(this->gravBodyInformation.at(k).mu / 1e9);                 /* must be in km^3/s^2 */
            spice->set_radiuseq(this->gravBodyInformation.at(k).radEquator / 1000.); /* must be in km */
            spice->set_radiusratio(this->gravBodyInformation.at(k).radiusRatio);
            spice->set_modeldictionarykey(this->gravBodyInformation.at(k).modelDictionaryKey);
        }
    }
}

// Match Vizard's inheritance rules for partial station and map commands.
// One-shot dialogs never enter this cache.
void VizInterface::rememberBroadcastOverlays(const vizProtobufferMessage::VizMessage& frame)
{
    for (const auto& update : frame.locations()) {
        auto& station = this->broadcastLocations[update.stationname()];
        auto next = update;
        if (next.parentbodyname().empty()) {
            next.set_parentbodyname(station.parentbodyname());
        }
        if (next.markerscale() <= 0) {
            next.set_markerscale(station.markerscale());
        }
        if (next.fieldofview() < 0.0001 || next.fieldofview() > 179.9999) { // [deg]
            next.set_fieldofview(station.fieldofview());
        }
        station.Swap(&next);
    }
    for (const auto& update : frame.quadmaps()) {
        auto& map = this->broadcastMaps[update.id()];
        map.set_id(update.id());
        map.set_ishidden(update.ishidden());
        if (!update.parentbodyname().empty()) {
            map.set_parentbodyname(update.parentbodyname());
        }
        if (!update.label().empty()) {
            map.set_label(update.label());
        }
        if (!update.vertices().empty()) {
            map.mutable_vertices()->CopyFrom(update.vertices());
        }
        if (!update.color().empty()) {
            map.mutable_color()->CopyFrom(update.color());
        }
    }
}

/*! The method in which the vizInterface writes a protobuffer with the information from the simulation.
 @param CurrentSimNanos The current sim time in nanoseconds
 */
void VizInterface::WriteProtobuffer(uint64_t CurrentSimNanos)
try {
    const bool sendScene =
        this->liveStream ||
        (this->noDisplay && (this->startupFramesSent < startupFrames || this->liveSettings.terminateVizard ||
                             std::any_of(
                                 this->cameraConfigBuffers.begin(),
                                 this->cameraConfigBuffers.end(),
                                 [CurrentSimNanos](const auto& camera) { return imageDue(camera, CurrentSimNanos); })));
    if (!sendScene && !this->broadcastStream && !this->saveFile) {
        return; // Keep pending epoch, settings and dialogs until a frame consumes them.
    }
    auto message = std::make_unique<vizProtobufferMessage::VizMessage>();

    // Only the publisher needs periodic setup. Do not mark the shared settings
    // fresh, since the same simulation step can also be recorded or sent directly.
    const auto now = Clock::now();
    const bool setup =
        !this->lastSettingsSendTime || this->settings.dataFresh || (this->saveFile && !this->outputStream.is_open());
    if (setup) {
        this->validateSceneInputs();
    }
    const bool refresh =
        this->broadcastStream && !setup &&
        std::chrono::duration<double>(now - *this->lastSettingsSendTime).count() >= this->broadcastSettingsSendDelay;
    // A periodic copy must also carry persistent overlays consumed on earlier steps.
    const bool separateBroadcast = refresh || (this->broadcastStream && setup &&
                                               (!this->broadcastLocations.empty() || !this->broadcastMaps.empty()));
    std::unique_ptr<vizProtobufferMessage::VizMessage> broadcastSetup;
    if (separateBroadcast) {
        broadcastSetup = std::make_unique<vizProtobufferMessage::VizMessage>();
    }
    if (setup || refresh) {
        validateCameraSettings(this->settings, this->bskLogger);
        auto* vizSettings = refresh ? broadcastSetup->mutable_settings() : message->mutable_settings();

        // define the viz ambient light setting
        vizSettings->set_ambient(this->settings.ambient);
        if (this->settings.ambient > 8.0 || (this->settings.ambient < 0.0 && this->settings.ambient != -1.0)) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard ambient light value must be within [0,8].  A value of %f was received.",
                this->settings.ambient);
        }

        // define if osculating orbit lines should be shown
        vizSettings->set_orbitlineson(this->settings.orbitLinesOn);
        if (abs(this->settings.orbitLinesOn) > 2) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard orbitLinesOn flag must be either -1, 0, 1 or 2.  A value of %d was received.",
                this->settings.orbitLinesOn);
        }

        // define if true orbit lines should be shown
        vizSettings->set_truetrajectorylineson(this->settings.trueTrajectoryLinesOn);
        if (abs(this->settings.trueTrajectoryLinesOn) > 5) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard trueTrajectoryLinesOn flag must be either -1, 0, 1 2, 3, 4 or "
                             "5.  A value of %d was received.",
                             this->settings.trueTrajectoryLinesOn);
        }

        // define if spacecraft axes should be shown
        vizSettings->set_spacecraftcson(this->settings.spacecraftCSon);
        if (abs(this->settings.spacecraftCSon) > 1) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard spacecraftCSon flag must be either -1, 0 or 1.  A value of %d was received.",
                this->settings.spacecraftCSon);
        }

        // define if planet axes should be shown
        vizSettings->set_planetcson(this->settings.planetCSon);
        if (abs(this->settings.planetCSon) > 1) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard planetCSon flag must be either -1, 0 or 1.  A value of %d was received.",
                this->settings.planetCSon);
        }

        // define the skyBox variable
        if (this->settings.skyBox.length() > 0) {
            vizSettings->set_skybox(this->settings.skyBox);
        }

        // define any pointing lines for Vizard
        for (size_t idx = 0; idx < this->settings.pointLineList.size(); idx++) {
            vizProtobufferMessage::VizMessage::PointLine* pl = vizSettings->add_pointlines();
            pl->set_tobodyname(this->settings.pointLineList[idx].toBodyName);
            pl->set_frombodyname(this->settings.pointLineList[idx].fromBodyName);
            for (int i = 0; i < 4; i++) {
                pl->add_linecolor(this->settings.pointLineList[idx].lineColor[i]);
            }
        }

        // define any keep in/out cones for Vizard
        for (size_t idx = 0; idx < this->settings.coneList.size(); idx++) {
            vizProtobufferMessage::VizMessage::KeepOutInCone* cone = vizSettings->add_keepoutincones();
            cone->set_iskeepin(this->settings.coneList[idx].isKeepIn);
            for (int i = 0; i < 3; i++) {
                cone->add_position(this->settings.coneList[idx].position_B[i]);
                cone->add_normalvector(this->settings.coneList[idx].normalVector_B[i]);
            }
            cone->set_incidenceangle(this->settings.coneList[idx].incidenceAngle * R2D); // Unity expects degrees
            cone->set_coneheight(this->settings.coneList[idx].coneHeight);
            cone->set_tobodyname(this->settings.coneList[idx].toBodyName);
            cone->set_frombodyname(this->settings.coneList[idx].fromBodyName);
            for (int i = 0; i < 4; i++) {
                cone->add_conecolor(this->settings.coneList[idx].coneColor[i]);
            }
            cone->set_conename(this->settings.coneList[idx].coneName);
        }

        // define if camera boresight line should be shown
        vizSettings->set_viewcameraboresighthud(this->settings.viewCameraBoresightHUD);
        if (abs(this->settings.viewCameraBoresightHUD) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard viewCameraBoresightHUD flag must be either -1, 0 or 1.  A value "
                             "of %d was received.",
                             this->settings.viewCameraBoresightHUD);
        }

        // define if camera cone should be shown
        vizSettings->set_viewcamerafrustumhud(this->settings.viewCameraFrustumHUD);
        if (abs(this->settings.viewCameraFrustumHUD) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard viewCameraFrustumHUD flag must be either -1, 0 or 1.  A value "
                             "of %d was received.",
                             this->settings.viewCameraFrustumHUD);
        }
        // define if camera HUD should be shown
        vizSettings->set_viewcameraviewhud(this->settings.viewCameraViewHUD);
        if (abs(this->settings.viewCameraViewHUD) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard viewCameraViewHUD flag must be either -1, 0 or 1.  A value of "
                             "%d was received.",
                             this->settings.viewCameraViewHUD);
        }

        // define if coordinate system labels should be shown
        vizSettings->set_showcslabels(this->settings.showCSLabels);
        if (abs(this->settings.showCSLabels) > 1) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard showCSLabels flag must be either -1, 0 or 1.  A value of %d was received.",
                this->settings.showCSLabels);
        }

        // define if celestial body labels should be shown
        vizSettings->set_showcelestialbodylabels(this->settings.showCelestialBodyLabels);
        if (abs(this->settings.showCelestialBodyLabels) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showCelestialBodyLabels flag must be either -1, 0 or 1.  A "
                             "value of %d was received.",
                             this->settings.showCelestialBodyLabels);
        }

        // define if spacecraft labels should be shown
        vizSettings->set_showspacecraftlabels(this->settings.showSpacecraftLabels);
        if (abs(this->settings.showSpacecraftLabels) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showSpacecraftLabels flag must be either -1, 0 or 1.  A value "
                             "of %d was received.",
                             this->settings.showSpacecraftLabels);
        }

        // define if camera labels should be shown
        vizSettings->set_showcameralabels(this->settings.showCameraLabels);
        if (abs(this->settings.showCameraLabels) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showCameraLabels flag must be either -1, 0 or 1.  A value of %d "
                             "was received.",
                             this->settings.showCameraLabels);
        }

        // define the GUI scaling factor
        vizSettings->set_customguireferenceheight(this->settings.customGUIReferenceHeight);
        if (this->settings.customGUIReferenceHeight < 300.0 && abs(this->settings.customGUIReferenceHeight) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard customGUIReferenceHeight flag must be either -1 or > 300.  A "
                             "value of %g was received.",
                             this->settings.customGUIReferenceHeight);
        }

        // define default spacecraft sprite behavior
        vizSettings->set_defaultspacecraftsprite(this->settings.defaultSpacecraftSprite);
        if (this->settings.spacecraftSpriteSize != -1) {
            vizSettings->set_spacecraftspritesize(this->settings.spacecraftSpriteSize);
        }

        if (this->settings.hasSpriteStyle) {
            writeSpriteStyle(*vizSettings->mutable_defaultspritestyle(), this->settings.spriteStyle, this->bskLogger);
        }

        // define if spacecraft should be shown as sprites
        vizSettings->set_showspacecraftassprites(this->settings.showSpacecraftAsSprites);
        if (abs(this->settings.showSpacecraftAsSprites) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showSpacecraftAsSprites flag must be either -1, 0 or 1.  A "
                             "value of %d was received.",
                             this->settings.showSpacecraftAsSprites);
        }

        // define if celestial objects should be shown as sprites
        vizSettings->set_showcelestialbodiesassprites(this->settings.showCelestialBodiesAsSprites);
        if (abs(this->settings.showCelestialBodiesAsSprites) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showCelestialBodiesAsSprites flag must be either -1, 0 or 1.  A "
                             "value of %d was received.",
                             this->settings.showCelestialBodiesAsSprites);
        }

        // define if the time should be shown using a 24h clock
        vizSettings->set_show24hrclock(this->settings.show24hrClock);
        if (abs(this->settings.show24hrClock) > 1) {
            bskLogger.bskLog(
                BSK_WARNING,
                "vizInterface: The Vizard show24hrClock flag must be either -1, 0 or 1.  A value of %d was received.",
                this->settings.show24hrClock);
        }

        // define if the data frame rate should be shown
        vizSettings->set_showdataratedisplay(this->settings.showDataRateDisplay);
        if (abs(this->settings.showDataRateDisplay) > 1) {
            bskLogger.bskLog(BSK_WARNING,
                             "vizInterface: The Vizard showDataRateDisplay flag must be either -1, 0 or 1.  A value of "
                             "%d was received.",
                             this->settings.showDataRateDisplay);
        }

        // define the keyboard driven camera rates
        vizSettings->set_keyboardangularrate(this->settings.keyboardAngularRate * R2D);
        vizSettings->set_keyboardzoomrate(this->settings.keyboardZoomRate);

        // add default thrust plume color
        if (this->settings.defaultThrusterColor[0] >= 0) {
            for (int i = 0; i < 4; i++) {
                vizSettings->add_defaultthrustercolor(this->settings.defaultThrusterColor[i]);
            }
        }

        vizSettings->set_defaultthrusterplumelifescalar(this->settings.defaultThrusterPlumeLifeScalar);
        vizSettings->set_orbitlinesegments(this->settings.orbitLineSegments);
        vizSettings->set_relativeorbitrange(this->settings.relativeOrbitRange);
        vizSettings->set_showhillframe(this->settings.showHillFrame);
        vizSettings->set_showvelocityframe(this->settings.showVelocityFrame);
        vizSettings->set_relativeorbitframe(this->settings.relativeOrbitFrame);
        vizSettings->set_maincameratarget(this->settings.mainCameraTarget);
        vizSettings->set_maincameratrackingpoint(this->settings.mainCameraTrackingPoint);
        vizSettings->set_showcenterofmass(this->settings.showCenterOfMass);
        vizSettings->set_spacecraftshadowbrightness(this->settings.spacecraftShadowBrightness);
        if (this->settings.heliocentricShadowLimit != -1) {
            vizSettings->set_heliocentricshadowlimit(this->settings.heliocentricShadowLimit);
        }
        if (this->settings.spacecraftReflectionQuality != -1) {
            vizSettings->set_spacecraftreflectionquality(this->settings.spacecraftReflectionQuality);
        }
        if (this->settings.planetshineMultiplier != -1.0) {
            vizSettings->set_planetshinemultiplier(this->settings.planetshineMultiplier);
        }
        vizSettings->set_spacecraftsizemultiplier(this->settings.spacecraftSizeMultiplier);
        vizSettings->set_spacecrafthelioviewsizemultiplier(this->settings.spacecraftHelioViewSizeMultiplier);
        vizSettings->set_forcestartatspacecraftlocalview(this->settings.forceStartAtSpacecraftLocalView);
        vizSettings->set_usesimplelocationmarkers(this->settings.useSimpleLocationMarkers);
        vizSettings->set_showlocationcommlines(this->settings.showLocationCommLines);
        vizSettings->set_showlocationcones(this->settings.showLocationCones);
        vizSettings->set_showlocationlabels(this->settings.showLocationLabels);
        vizSettings->set_atmospheresoff(this->settings.atmospheresOff);
        vizSettings->set_scviewtoplanetviewboundarymultiplier(this->settings.scViewToPlanetViewBoundaryMultiplier);
        vizSettings->set_planetviewtohelioviewboundarymultiplier(
            this->settings.planetViewToHelioViewBoundaryMultiplier);
        vizSettings->set_sunintensity(this->settings.sunIntensity);
        vizSettings->set_attenuatesunlightwithdistance(this->settings.attenuateSunLightWithDistance);
        vizSettings->set_showlightlabels(this->settings.showLightLabels);
        vizSettings->set_celestialbodyhelioviewsizemultiplier(this->settings.celestialBodyHelioViewSizeMultiplier);
        vizSettings->set_showmissiontime(this->settings.showMissionTime);
        vizSettings->set_keyboardliveinput(this->settings.keyboardLiveInput);
        vizSettings->set_messagebuffersize(this->settings.messageBufferSize);
        vizSettings->set_truepathrelativebody(this->settings.truePathRelativeBody);
        vizSettings->set_truepathrotatingframe(this->settings.truePathRotatingFrame);
        vizSettings->set_truepathfixedframe(this->settings.truePathFixedFrame);
        vizSettings->set_showquadmaplabels(this->settings.showQuadMapLabels);
        vizSettings->set_spacecraftorbitlinewidth(this->settings.spacecraftOrbitLineWidth);
        vizSettings->set_celestialbodyorbitlinewidth(this->settings.celestialBodyOrbitLineWidth);
        vizSettings->set_linesandframeslinewidth(this->settings.linesAndFramesLineWidth);
        vizSettings->set_uselinerenderersfortargetlinesandframes(
            this->settings.useLineRenderersForTargetLinesAndFrames);
        for (size_t i = 0; i < settings.osculatingOrbitLineRange.size(); i++) {
            vizSettings->add_osculatingorbitlinerange(
                static_cast<int32_t>(std::lround(this->settings.osculatingOrbitLineRange[i] * R2D)));
        }
        for (size_t i = 0; i < settings.osculatingGroundTrackRange.size(); i++) {
            vizSettings->add_osculatinggroundtrackrange(
                static_cast<int32_t>(std::lround(this->settings.osculatingGroundTrackRange[i] * R2D)));
        }
        vizSettings->set_showosculatinggroundtracklines(this->settings.showOsculatingGroundTrackLines);
        vizSettings->set_showtruepathgroundtracklines(this->settings.showTruePathGroundTrackLines);

        // define actuator GUI settings
        for (size_t idx = 0; idx < this->settings.actuatorGuiSettingsList.size(); idx++) {
            vizProtobufferMessage::VizMessage::ActuatorSettings* al = vizSettings->add_actuatorsettings();
            al->set_spacecraftname(this->settings.actuatorGuiSettingsList[idx].spacecraftName);
            al->set_viewthrusterpanel(this->settings.actuatorGuiSettingsList[idx].viewThrusterPanel);
            al->set_viewthrusterhud(this->settings.actuatorGuiSettingsList[idx].viewThrusterHUD);
            al->set_viewrwpanel(this->settings.actuatorGuiSettingsList[idx].viewRWPanel);
            al->set_viewrwhud(this->settings.actuatorGuiSettingsList[idx].viewRWHUD);
            al->set_showthrusterlabels(this->settings.actuatorGuiSettingsList[idx].showThrusterLabels);
            al->set_showrwlabels(this->settings.actuatorGuiSettingsList[idx].showRWLabels);
        }

        // define instrument GUI settings
        for (size_t idx = 0; idx < this->settings.instrumentGuiSettingsList.size(); idx++) {
            vizProtobufferMessage::VizMessage::InstrumentSettings* il = vizSettings->add_instrumentsettings();
            il->set_spacecraftname(this->settings.instrumentGuiSettingsList[idx].spacecraftName);
            il->set_viewcsspanel(this->settings.instrumentGuiSettingsList[idx].viewCSSPanel);
            il->set_viewcsscoverage(this->settings.instrumentGuiSettingsList[idx].viewCSSCoverage);
            il->set_viewcssboresight(this->settings.instrumentGuiSettingsList[idx].viewCSSBoresight);
            il->set_showcsslabels(this->settings.instrumentGuiSettingsList[idx].showCSSLabels);
            il->set_showgenericsensorlabels(this->settings.instrumentGuiSettingsList[idx].showGenericSensorLabels);
            il->set_showtransceiverlabels(this->settings.instrumentGuiSettingsList[idx].showTransceiverLabels);
            il->set_showtransceiverfrustum(this->settings.instrumentGuiSettingsList[idx].showTransceiverFrustum);
            il->set_showgenericstoragepanel(this->settings.instrumentGuiSettingsList[idx].showGenericStoragePanel);
            il->set_showmultishapelabels(this->settings.instrumentGuiSettingsList[idx].showMultiShapeLabels);
        }

        // define scene object custom object shapes
        for (size_t idx = 0; idx < this->settings.customModelList.size(); idx++) {
            vizProtobufferMessage::VizMessage::CustomModel* cm = vizSettings->add_custommodels();
            CustomModel* cmp = &(this->settings.customModelList[idx]);
            cm->set_modelpath(cmp->modelPath);
            for (size_t i = 0; i < cmp->simBodiesToModify.size(); i++) {
                cm->add_simbodiestomodify(cmp->simBodiesToModify[i]);
            }
            for (size_t i = 0; i < 3; i++) {
                cm->add_offset(cmp->offset[i]);
                cm->add_rotation(cmp->rotation[i] * R2D); // Unity expects degrees
                cm->add_scale(cmp->scale[i]);
            }
            cm->set_customtexturepath(cmp->customTexturePath);
            cm->set_normalmappath(cmp->normalMapPath);
            cm->set_shader(cmp->shader);
            for (size_t i = 0; i < cmp->color.size(); i++) {
                cm->add_color(cmp->color[i]);
            }
        }

        // define camera settings
        for (size_t idx = 0; idx < this->settings.stdCameraList.size(); idx++) {
            vizProtobufferMessage::VizMessage::StandardCameraSettings* sc = vizSettings->add_standardcamerasettings();
            StdCameraSettings* scp = &(this->settings.stdCameraList[idx]);
            sc->set_spacecraftname(scp->spacecraftName);
            sc->set_setmode(scp->setMode);
            sc->set_showhudelementsinimage(scp->showHUDElementsInImage);
            if (scp->fieldOfView < 0)
                sc->set_fieldofview(-1.0);
            else {
                sc->set_fieldofview(scp->fieldOfView * R2D); // Unity expects degrees
            }
            sc->set_bodytarget(scp->bodyTarget);
            sc->set_setview(scp->setView);
            for (size_t i = 0; i < 3; i++) {
                sc->add_pointingvector(scp->pointingVector_B[i]);
            }
            if (v3Norm(scp->position_B) > 0.00001) {
                for (size_t i = 0; i < 3; i++) {
                    sc->add_position(scp->position_B[i]);
                }
            }
            sc->set_displayname(scp->displayName);
        }

        this->lastSettingsSendTime = now;
        this->settings.dataFresh = false;
    }

    /*! Send the Vizard live settings */
    vizProtobufferMessage::VizMessage::LiveVizSettingsPb* liveVizSettings;
    liveVizSettings = new vizProtobufferMessage::VizMessage::LiveVizSettingsPb;

    // define any pointing lines for Vizard
    for (size_t idx = 0; idx < this->liveSettings.targetLineList.size(); idx++) {
        vizProtobufferMessage::VizMessage::PointLine* pl = liveVizSettings->add_targetlines();
        pl->set_tobodyname(this->liveSettings.targetLineList[idx].toBodyName);
        pl->set_frombodyname(this->liveSettings.targetLineList[idx].fromBodyName);
        for (int i = 0; i < 4; i++) {
            pl->add_linecolor(this->liveSettings.targetLineList[idx].lineColor[i]);
        }
    }
    liveVizSettings->set_relativeorbitchief(this->liveSettings.relativeOrbitChief);
    liveVizSettings->set_terminatevizard(this->liveSettings.terminateVizard);
    liveVizSettings->set_playbackpaused(this->liveSettings.playbackPaused);
    liveVizSettings->set_playbackinrealtime(this->liveSettings.playbackInRealTime);
    liveVizSettings->set_playbackmultiplier(this->liveSettings.playbackMultiplier);
    message->set_allocated_livesettings(liveVizSettings);

    // Send dialog panel info to Vizard
    for (size_t k = 0; k < this->vizEventDialogs.size(); k++) {
        vizProtobufferMessage::VizEventDialog* panel = message->add_vizeventdialogs();
        panel->set_eventhandlerid(this->vizEventDialogs.at(k)->eventHandlerID);
        panel->set_displaystring(this->vizEventDialogs.at(k)->displayString);
        for (size_t idx = 0; idx < this->vizEventDialogs.at(k)->userOptions.size(); idx++) {
            panel->add_useroptions(this->vizEventDialogs.at(k)->userOptions[idx]);
        }
        panel->set_durationofdisplay(this->vizEventDialogs.at(k)->durationOfDisplay);
        panel->set_usesimelapsedtimeforduration(this->vizEventDialogs.at(k)->useSimElapsedTimeForDuration);
        panel->set_useconfirmationpanel(this->vizEventDialogs.at(k)->useConfirmationPanel);
        panel->set_hideonselection(this->vizEventDialogs.at(k)->hideOnSelection);
        panel->set_dialogformat(this->vizEventDialogs.at(k)->dialogFormat);
    }
    this->vizEventDialogs.clear(); // Panel requests should only send to Vizard once

    /*! Write timestamp output msg */
    vizProtobufferMessage::VizMessage::TimeStamp* time = new vizProtobufferMessage::VizMessage::TimeStamp;
    time->set_framenumber(this->FrameNumber);
    time->set_simtimeelapsed((double)CurrentSimNanos);
    message->set_allocated_currenttime(time);

    /*! write epoch msg */
    if (this->epochMsgStatus.dataFresh || setup || refresh) {
        auto* epoch =
            refresh && !this->epochMsgStatus.dataFresh ? broadcastSetup->mutable_epoch() : message->mutable_epoch();
        epoch->set_year(this->epochMsgBuffer.year);
        epoch->set_month(this->epochMsgBuffer.month);
        epoch->set_day(this->epochMsgBuffer.day);
        epoch->set_hours(this->epochMsgBuffer.hours);
        epoch->set_minutes(this->epochMsgBuffer.minutes);
        epoch->set_seconds(this->epochMsgBuffer.seconds);
        this->epochMsgStatus.dataFresh = false;
    }

    /*! write the Locations protobuffer messages */
    std::vector<LocationPbMsg>::iterator glIt;
    for (glIt = this->locations.begin(); glIt != this->locations.end(); glIt++) {
        vizProtobufferMessage::VizMessage::Location* glp = message->add_locations();
        glp->set_stationname(glIt->stationName);
        glp->set_parentbodyname(glIt->parentBodyName);
        glp->set_fieldofview(glIt->fieldOfView * R2D);
        glp->set_range(glIt->range);
        for (int i = 0; i < 3; i++) {
            glp->add_r_gp_p(glIt->r_GP_P[i]);
            glp->add_ghat_p(glIt->gHat_P[i]);
        }
        for (int i = 0; i < 4; i++) {
            glp->add_color(glIt->color[i]);
        }
        glp->set_markerscale(glIt->markerScale);
        glp->set_ishidden(glIt->isHidden);
        glp->set_label(glIt->label);
        glp->set_showlabel(visibility(glIt->showLabel, this->bskLogger, "showLabel"));
    }
    this->locations.clear(); // Locations should only send to Vizard once

    // Write QuadMap messages
    for (size_t k = 0; k < this->quadMaps.size(); k++) {
        vizProtobufferMessage::VizMessage::QuadMap* qm = message->add_quadmaps();
        qm->set_id(this->quadMaps.at(k)->ID);
        qm->set_parentbodyname(this->quadMaps.at(k)->parentBodyName);
        for (size_t idx = 0; idx < this->quadMaps.at(k)->vertices.size(); idx++) {
            qm->add_vertices(this->quadMaps.at(k)->vertices[idx]);
        }
        for (size_t idx = 0; idx < this->quadMaps.at(k)->color.size(); idx++) {
            qm->add_color(this->quadMaps.at(k)->color[idx]);
        }
        qm->set_ishidden(this->quadMaps.at(k)->isHidden);
        qm->set_label(this->quadMaps.at(k)->label);
    }
    this->quadMaps.clear(); // QuadMaps should only send to Vizard once

    for (size_t iCraft = 0; iCraft < scData.size(); ++iCraft) {
        auto* scIt = &scData[iCraft];
        vizProtobufferMessage::VizMessage::Spacecraft* scp = message->add_spacecraft();
        scp->set_spacecraftname(scIt->spacecraftName);
        for (int i = 0; i < 3; i++) {
            scp->add_position(scIt->scStateMsgBuffer.r_BN_N[i]);
            scp->add_velocity(scIt->scStateMsgBuffer.v_BN_N[i]);
            scp->add_rotation(scIt->scStateMsgBuffer.sigma_BN[i]);
        }
        // Retain the precision of the body-frame offset even at interplanetary distances.
        auto& mass = scIt->scMassInMsg;
        if (mass.isLinked() && mass.isWritten() && mass.timeWritten() == scIt->scStateInMsgStatus.lastTimeTag) {
            const auto sample = mass();
            const auto& c = sample.c_B;
            if (!std::isfinite(c[0]) || !std::isfinite(c[1]) || !std::isfinite(c[2])) {
                this->bskLogger.bskLog(
                    BSK_ERROR, "vizInterface: Nonfinite center of mass for %s.", scIt->spacecraftName.c_str());
            }
            auto* offset = scp->mutable_centerofmass_b();
            offset->set_x(c[0]);
            offset->set_y(c[1]);
            offset->set_z(c[2]);

            // C can move through B at nonzero speed. Use the integrated velocity even at zero offset.
            const auto& state = scIt->scStateMsgBuffer;
            const auto& vC = state.v_CN_N;
            const auto& vB = state.v_BN_N;
            if (vC[0] != vB[0] || vC[1] != vB[1] || vC[2] != vB[2]) {
                for (double component : vC) {
                    if (!std::isfinite(component)) {
                        this->bskLogger.bskLog(BSK_ERROR,
                                               "vizInterface: Nonfinite center of mass velocity for %s.",
                                               scIt->spacecraftName.c_str());
                    }
                    scp->add_centerofmassvelocity(component);
                }
            }
        }

        scp->set_alwaysshowassprite(scIt->alwaysShowAsSprite);
        scp->set_showlabel(visibility(scIt->showLabel, this->bskLogger, "showLabel"));
        scp->set_displaylabel(scIt->displayLabel);
        scp->set_statustext(scIt->statusText);
        if (!scIt->statusText.empty()) {
            scp->set_statuscolor(rgbaBytes(scIt->statusColor, this->bskLogger));
        }
        writeLocationLinks(*scp, *scIt, this->bskLogger);

        // Headless camera exposures can skip intervening recorded frames.
        const bool snapshot = this->noDisplay && sendScene;
        this->writeSpriteUpdate(iCraft, *scp, snapshot);

        // An explicit zero after an active outline clears it. Keep legacy frames unchanged.
        const bool updated = scIt->modelOutlineInMsg.isLinked() && scIt->modelOutlineInMsg.isWritten();
        const auto& outline = updated ? scIt->modelOutlineInMsg() : scIt->modelOutline;
        if ((updated || scIt->modelOutlineSent || !sameOutline(outline, {})) &&
            (!scIt->modelOutlineSent || snapshot || !sameOutline(outline, scIt->lastModelOutline))) {
            writeModelOutline(*scp->mutable_modeloutline(), outline, this->bskLogger);
            scIt->lastModelOutline = outline;
            scIt->modelOutlineSent = true;
        }

        /*! Write RW output msg */
        for (size_t idx = 0; idx < (size_t)scIt->rwInMsgs.size(); idx++) {
            vizProtobufferMessage::VizMessage::ReactionWheel* rwheel = scp->add_reactionwheels();
            rwheel->set_wheelspeed(scIt->rwInMessage[idx].Omega);
            rwheel->set_wheeltorque(scIt->rwInMessage[idx].u_current);
        }

        /*! Write Thr output msg */
        for (size_t idx = 0; idx < (size_t)scIt->thrInMsgs.size(); idx++) {
            vizProtobufferMessage::VizMessage::Thruster* thr = scp->add_thrusters();
            thr->set_currentthrust(scIt->thrOutputMessage[idx].thrustForce);
            if (scIt->thrInfo[idx].color[0] >= 0) {
                for (int i = 0; i < 4; i++) {
                    thr->add_color(scIt->thrInfo[idx].color[i]);
                }
            }
        }

        // Write CSS output msg
        for (size_t idx = 0; idx < (size_t)scIt->cssInMsgs.size(); idx++) {
            vizProtobufferMessage::VizMessage::CoarseSunSensor* css = scp->add_css();
            css->set_currentmsmt(scIt->cssInMessage[idx].signal);
        }

        // Write generic sensor messages
        for (size_t idx = 0; idx < (size_t)scIt->genericSensorList.size(); idx++) {
            vizProtobufferMessage::VizMessage::GenericSensor* gs = scp->add_genericsensors();
            gs->set_ishidden(scIt->genericSensorList[idx]->isHidden);
            gs->set_label(scIt->genericSensorList[idx]->label);
            gs->set_showlabel(visibility(scIt->genericSensorList[idx]->showLabel, this->bskLogger, "showLabel"));
            gs->set_activitystatus((int)scIt->genericSensorList[idx]->genericSensorCmd);
        }

        // Write Ellipsoid messages
        for (size_t idx = 0; idx < (size_t)scIt->ellipsoidList.size(); idx++) {
            vizProtobufferMessage::VizMessage::Ellipsoid* el = scp->add_ellipsoids();
            el->set_ison(scIt->ellipsoidList[idx]->isOn);
            el->set_usebodyframe(scIt->ellipsoidList[idx]->useBodyFrame);
            for (int j = 0; j < 3; j++) {
                el->add_position(scIt->ellipsoidList[idx]->position[j]);
                el->add_semimajoraxes(scIt->ellipsoidList[idx]->semiMajorAxes[j]);
            }
            for (uint64_t j = 0; j < scIt->ellipsoidList[idx]->color.size(); j++) {
                el->add_color(scIt->ellipsoidList[idx]->color[j]);
            }
            el->set_showgridlines(scIt->ellipsoidList[idx]->showGridLines);
            el->set_unlit(scIt->ellipsoidList[idx]->unlit);
        }

        // Write transceiver messages
        for (size_t idx = 0; idx < (size_t)scIt->transceiverList.size(); idx++) {
            vizProtobufferMessage::VizMessage::Transceiver* tr = scp->add_transceivers();
            tr->set_ishidden(scIt->transceiverList[idx]->isHidden);
            tr->set_transmitstatus(scIt->transceiverList[idx]->transceiverState);
            tr->set_animationspeed(scIt->transceiverList[idx]->animationSpeed);
        }

        // Write generic storage device messages
        for (size_t idx = 0; idx < (size_t)scIt->genericStorageList.size(); idx++) {
            vizProtobufferMessage::VizMessage::GenericStorage* gsd = scp->add_storagedevices();
            gsd->set_currentvalue(scIt->genericStorageList[idx]->currentValue);
            gsd->set_maxvalue(scIt->genericStorageList[idx]->maxValue);
        }

        // Write light device messages
        for (size_t idx = 0; idx < (size_t)scIt->lightList.size(); idx++) {
            vizProtobufferMessage::VizMessage::Light* ld = scp->add_lights();
            /* light on integer can only be 1, 0 or -1*/
            if (scIt->lightList[idx]->lightOn > 1) {
                scIt->lightList[idx]->lightOn = 1;
            } else if (scIt->lightList[idx]->lightOn < 0) {
                scIt->lightList[idx]->lightOn = -1;
            }
            ld->set_lighton(scIt->lightList[idx]->lightOn);
        }

        scp->set_showosculatingorbitline(
            visibility(scIt->showOsculatingOrbitLine, this->bskLogger, "showOsculatingOrbitLine"));
        scp->set_showtruetrajectoryline(
            visibility(scIt->showTrueTrajectoryLine, this->bskLogger, "showTrueTrajectoryLine"));
        scp->set_showosculatinggroundtrack(
            visibility(scIt->showOsculatingGroundTrack, this->bskLogger, "showOsculatingGroundTrack"));
        scp->set_showtruetrajectorygroundtrack(
            visibility(scIt->showTrueTrajectoryGroundTrack, this->bskLogger, "showTrueTrajectoryGroundTrack"));

        /* set spacecraft osculating orbit line color */
        for (size_t i = 0; i < scIt->oscOrbitLineColor.size(); i++) {
            scp->add_oscorbitlinecolor(scIt->oscOrbitLineColor[i]);
        }

        /* set spacecraft true orbit line color */
        for (size_t i = 0; i < scIt->trueTrajectoryLineColor.size(); i++) {
            scp->add_truetrajectorylinecolor(scIt->trueTrajectoryLineColor[i]);
        }

        /* set spacecraft ground track line color */
        for (size_t i = 0; i < scIt->groundTrackLineColor.size(); i++) {
            scp->add_groundtracklinecolor(scIt->groundTrackLineColor[i]);
        }

        /* set spacecraft celestialbody on which to draw a ground track */
        scp->set_groundtrackbodyname(scIt->groundTrackBodyName);

        // Write Multi-Shape-Model messages
        for (size_t idx = 0; idx < (size_t)scIt->msmInfo.msmList.size(); idx++) {
            vizProtobufferMessage::VizMessage::MultiShape* msmp = scp->add_multishapes();

            msmp->set_ison(scIt->msmInfo.msmList[idx]->isOn);
            msmp->set_currentvalue(scIt->msmInfo.msmList[idx]->currentValue);
        }
    }

    /*! Write camera output msg */
    for (size_t camCounter = 0; camCounter < this->cameraConfInMsgs.size(); camCounter++) {
        if ((this->cameraConfInMsgs[camCounter].isLinked() && this->cameraConfMsgStatus[camCounter].dataFresh) ||
            this->cameraConfigBuffers[camCounter].cameraID >= 0) {
            /*! This corrective rotation allows unity to place the camera as is expected by the python setting. Unity
             * has a -x pointing camera, with z vertical on the sensor, and y horizontal which is not the OpNav frame: z
             * point, x horizontal, y vertical (down) */
            double sigma_CuC[3], unityCameraMRP[3]; /*! Cu is the unity Camera frame */
            v3Set(1. / 3, 1. / 3, -1. / 3, sigma_CuC);
            addMRP(this->cameraConfigBuffers[camCounter].sigma_CB, sigma_CuC, unityCameraMRP);
            vizProtobufferMessage::VizMessage::CameraConfig* camera = message->add_cameras();
            for (int j = 0; j < 3; j++) {
                if (j < 2) {
                    camera->add_resolution(this->cameraConfigBuffers[camCounter].resolution[j]);
                }
                camera->add_cameradir_b(unityCameraMRP[j]);
                camera->add_camerapos_b(this->cameraConfigBuffers[camCounter].cameraPos_B[j]);
            }
            // Vizard uses the wire interval for screenshot files. DirectComm requests use the BSK interval.
            camera->set_renderrate(this->saveCameraImagesInVizard ? this->cameraConfigBuffers[camCounter].renderRate
                                                                  : 0);
            camera->set_cameraid(this->cameraConfigBuffers[camCounter].cameraID);
            camera->set_fieldofview(this->cameraConfigBuffers[camCounter].fieldOfView * R2D); // Unity expects degrees
            camera->set_skybox(this->cameraConfigBuffers[camCounter].skyBox);
            camera->set_parentname(this->cameraConfigBuffers[camCounter].parentName);
            camera->set_postprocessingon(this->cameraConfigBuffers[camCounter].postProcessingOn);
            camera->set_ppfocusdistance(this->cameraConfigBuffers[camCounter].ppFocusDistance);
            camera->set_ppaperture(this->cameraConfigBuffers[camCounter].ppAperture);
            camera->set_ppfocallength(this->cameraConfigBuffers[camCounter].ppFocalLength * 1000.); // Unity expects mm
            camera->set_ppmaxblursize(this->cameraConfigBuffers[camCounter].ppMaxBlurSize);
            camera->set_updatecameraparameters(this->cameraConfigBuffers[camCounter].updateCameraParameters);
            camera->set_rendermode(this->cameraConfigBuffers[camCounter].renderMode);
            if (this->cameraConfigBuffers[camCounter].depthMapClippingPlanes[0] > 0.0) {
                for (int j = 0; j < 2; j++) {
                    camera->add_depthmapclippingplanes(this->cameraConfigBuffers[camCounter].depthMapClippingPlanes[j]);
                }
            }
            camera->set_showhudelementsinimage(this->cameraConfigBuffers[camCounter].showHUDElementsInImage);
        }
    }

    /*! Write spice output msgs */
    for (size_t k = 0; k < this->gravBodyInformation.size(); k++) {
        if (this->spiceInMsgStatus[k].dataFresh) {
            vizProtobufferMessage::VizMessage::CelestialBody* spice = message->add_celestialbodies();
            spice->set_bodyname(this->gravBodyInformation.at(k).bodyName);
            for (int i = 0; i < 3; i++) {
                spice->add_position(this->spiceMessage[k].PositionVector[i]);
                spice->add_velocity(this->spiceMessage[k].VelocityVector[i]);
                for (int j = 0; j < 3; j++) {
                    spice->add_rotation(this->spiceMessage[k].J20002Pfix[i][j]);
                }
            }
        }
    }

    if (setup) {
        this->addSceneSetup(*message);
    }
    const auto serialize = [this](const auto& frame) {
        std::string data;
        if (!frame.SerializeToString(&data)) {
            this->bskLogger.bskError("Could not serialize Vizard SIM_UPDATE.");
        }
        return data;
    };
    // Share the serialized bytes unless the broadcast needs its own setup.
    std::string serializedMessage;
    if (this->saveFile || sendScene || !separateBroadcast) {
        serializedMessage = serialize(*message);
    }
    if (this->broadcastStream) {
        this->rememberBroadcastOverlays(*message);
        if (separateBroadcast) {
            broadcastSetup->MergeFrom(*message);
            if (refresh) {
                this->addSceneSetup(*broadcastSetup);
            }
            broadcastSetup->clear_locations();
            broadcastSetup->clear_quadmaps();
            for (const auto& entry : this->broadcastLocations) {
                *broadcastSetup->add_locations() = entry.second;
            }
            for (const auto& entry : this->broadcastMaps) {
                *broadcastSetup->add_quadmaps() = entry.second;
            }
            this->broadcast("SIM_UPDATE", serialize(*broadcastSetup));
        } else if (setup) {
            this->broadcast("SIM_UPDATE", serializedMessage);
        } else {
            // Append just the protobuf flag for subscribers. The file and
            // direct connection reuse the original serialized frame.
            static const std::string setupRequired = [] {
                vizProtobufferMessage::VizMessage flag;
                flag.set_requiressetup(true);
                return flag.SerializeAsString();
            }();
            const auto originalSize = serializedMessage.size();
            serializedMessage.append(setupRequired);
            this->broadcast("SIM_UPDATE", serializedMessage);
            serializedMessage.resize(originalSize);
        }
    }
    auto& pending = this->pendingSceneChanges;
    if (this->noDisplay && !sendScene) {
        // A recording or broadcast consumed these changes before the next camera exposure.
        if (message->has_settings()) {
            pending.set_allocated_settings(message->release_settings());
        }
        if (message->has_epoch()) {
            pending.set_allocated_epoch(message->release_epoch());
        }
        pending.mutable_locations()->MergeFrom(message->locations());
        pending.mutable_quadmaps()->MergeFrom(message->quadmaps());
        pending.mutable_vizeventdialogs()->MergeFrom(message->vizeventdialogs());
    } else if (sendScene && pending.ByteSizeLong() > 0) {
        // New settings replace older ones. Repeated events must reach the viewer in order.
        if (message->has_settings()) {
            pending.clear_settings();
        }
        if (message->has_epoch()) {
            pending.clear_epoch();
        }
        std::string scene;
        if (!pending.SerializeToString(&scene)) {
            bskLogger.bskError("Could not serialize Vizard SIM_UPDATE changes for %s.", this->requestEndpoint.c_str());
        }
        // Protobuf merges concatenated field streams. Reuse the frame without replaying events in the file.
        if (pending.has_settings()) {
            // The deferred setup belongs to the direct connection only.
            this->addSceneSetup(*message);
            scene.append(serialize(*message));
        } else {
            scene.append(serializedMessage);
        }
        this->exchangeFrame(scene, CurrentSimNanos);
        pending.Clear();
    } else if (sendScene) {
        this->exchangeFrame(serializedMessage, CurrentSimNanos);
    }
    if (this->saveFile && !this->liveSettings.terminateVizard) {
        // Record this step's fields once, only after any required exchange succeeds.
        if (!this->outputStream.is_open()) {
            this->openRecording();
        }
        uint8_t prefix[5]; // A 32-bit varint occupies at most five bytes.
        const auto* end = google::protobuf::io::CodedOutputStream::WriteVarint32ToArray(
            static_cast<uint32_t>(serializedMessage.size()), prefix);
        this->outputStream.write(reinterpret_cast<const char*>(prefix), end - prefix);
        this->outputStream.write(serializedMessage.data(), static_cast<std::streamsize>(serializedMessage.size()));
        if (!this->outputStream.flush()) {
            bskLogger.bskError("Could not write Vizard recording to %s.", this->protoFilename.c_str());
        }
    }
} catch (...) {
    this->closeConnection();
    throw;
}

void VizInterface::broadcast(const char* topic, const std::string& data)
{
    if (zmq_send(this->publisherSocket, topic, std::strlen(topic), ZMQ_SNDMORE | ZMQ_DONTWAIT) < 0 ||
        zmq_send(this->publisherSocket, data.data(), data.size(), ZMQ_DONTWAIT) < 0) {
        bskLogger.bskError(
            "Could not broadcast %s at %s: %s", topic, this->broadcastEndpoint.c_str(), zmq_strerror(zmq_errno()));
    }
}

void VizInterface::exchangeFrame(const std::string& data, uint64_t currentSimNanos)
{
    if (this->startupFramesSent == 0) {
        this->receivePong(); // Second startup PING, queued by waitForConnection().
    }
    this->sendRequest("SIM_UPDATE", &data);
    if (this->liveSettings.terminateVizard) {
        this->broadcastStream = false;
        this->liveStream = false;
        this->noDisplay = false;
        return;
    }

    ZmqMessage status;
    if (!status.isInitialized()) {
        this->requestError("Failed to initialize the Vizard status response");
    }
    this->receiveReply(status.get());
    if (status.text() == "SCENE_MISMATCH" && status.hasMore()) {
        ZmqMessage detail;
        if (!detail.isInitialized()) {
            this->requestError("Could not initialize the Vizard scene mismatch response");
        }
        this->receiveReply(detail.get());
        const auto reason = detail.text();
        // Only forward a short, single-line diagnostic from the remote viewer.
        if (detail.hasMore() || reason.empty() || reason.size() > 256 ||
            !std::all_of(reason.begin(), reason.end(), [](char c) { return c >= ' ' && c <= '~'; })) {
            this->requestError("Invalid Vizard SCENE_MISMATCH diagnostic");
        }
        const std::string message = "SCENE_MISMATCH. " + std::string(reason) + " Restart Vizard to load this scene.";
        this->requestError(message.c_str());
    }
    if (status.text() != "OK" || status.hasMore()) {
        this->requestError("Invalid Vizard SIM_UPDATE reply. Expected OK or SCENE_MISMATCH with a diagnostic");
    }
    if (this->startupFramesSent == 0) {
        this->requestDeadline = Clock::time_point::max(); // Interactive users can pause after startup.
        bskLogger.bskLog(BSK_INFORMATION, "Vizard acknowledged the first scene at %s", this->requestEndpoint.c_str());
    }
    if (this->startupFramesSent < startupFrames) {
        ++this->startupFramesSent;
    }
    if (this->liveStream) {
        this->receiveUserInput(currentSimNanos);
    }
    for (size_t index = 0; index < this->cameraConfigBuffers.size(); ++index) {
        if (imageDue(this->cameraConfigBuffers[index], currentSimNanos)) {
            this->requestImage(index, currentSimNanos);
        }
    }
    if (this->noDisplay) {
        // Finish the keep-alive even if no further exposure is scheduled.
        this->sendRequest("PING");
        this->receivePong();
    }
}

/*! Update this module at the task rate
 @param CurrentSimNanos The current sim time
 */
void VizInterface::UpdateState(uint64_t CurrentSimNanos)
try {
    if (((this->liveStream || this->noDisplay) && !this->requesterSocket) ||
        (this->broadcastStream && !this->publisherSocket)) {
        bskLogger.bskError("Reset the Vizard connection before advancing the simulation.");
    }
    if (this->connectionPending && !this->waitForConnection(0)) {
        this->requestError("Call waitForConnection before advancing a simulation with a deferred Vizard handshake.");
    }
    this->FrameNumber += 1;
    ReadBSKMessages();
    if (CurrentSimNanos > 0) {
        WriteProtobuffer(CurrentSimNanos);
    }
} catch (...) {
    this->closeConnection();
    throw;
}

/*! Method to add a Vizard instrument camera module to vizInterface
 @param tmpMsg Camera configuration msg
 */
void VizInterface::addCamMsgToModule(Message<CameraConfigMsgPayload>* tmpMsg)
{
    /* add the message reader to the vector of input messages */
    this->cameraConfInMsgs.push_back(tmpMsg->addSubscriber());

    /* expand vector of camera status and data buffer information */
    MsgCurrStatus tmpStatusMsg = {};
    this->cameraConfMsgStatus.push_back(tmpStatusMsg);

    CameraConfigMsgPayload tmpCamConfigMsg = {};
    tmpCamConfigMsg.cameraID = -1;
    tmpCamConfigMsg.skyBox[0] = '\0';
    tmpCamConfigMsg.renderRate = 0;
    this->cameraConfigBuffers.push_back(tmpCamConfigMsg);

    /* create output message */
    addOwnedMessage(this->ownedOpnavImageOutMsgs, this->opnavImageOutMsgs);

    /* create image pointer */
    void* imgPtr = NULL;
    this->bskImagePtrs.push_back(imgPtr);
}

/*! During liveStream mode, ask Vizard for any user inputs recorded since the last timestep.
    Parse and package into VizUserInputMsgPayload for handling in Python.
 @param CurrentSimNanos The current sim time
 */
void VizInterface::receiveUserInput(uint64_t CurrentSimNanos)
{

    this->sendRequest("REQUEST_INPUT");

    /* Expect Vizard to send a status string on the socket, then the protobuffer
            Status string can be: "VIZARD_INPUT" or "ERROR" */
    ZmqMessage vizResponse;
    if (!vizResponse.isInitialized()) {
        this->requestError("Failed to initialize the Vizard user-input response.");
    }
    this->receiveReply(vizResponse.get());
    if (vizResponse.text() == "ERROR") {
        this->requestError("Vizard rejected REQUEST_INPUT.");
    }
    if (vizResponse.text() != "VIZARD_INPUT" || !vizResponse.hasMore()) {
        this->requestError("Invalid Vizard input reply. Expected VIZARD_INPUT followed by a protobuf.");
    }

    // An empty protobuf is valid when Vizard has no input events.
    const int inputSize = this->receiveReply(vizResponse.get());
    vizProtobufferMessage::VizInput msgRecv;
    if (vizResponse.hasMore() || !msgRecv.ParseFromArray(vizResponse.data(), inputSize)) {
        this->requestError("Invalid Vizard input reply. Expected a single valid VizInput protobuf.");
    }

    // Set up output VizUserInputMsgPayload message
    VizUserInputMsgPayload outMsgBuffer;
    outMsgBuffer = this->userInputMsg.zeroMsgPayload;
    outMsgBuffer.frameNumber = static_cast<int>(msgRecv.framenumber());

    // Parse keyboard inputs
    const std::string& keys = msgRecv.keyinputs().keys();
    if (keys.length() > 0) {
        outMsgBuffer.keyboardInput = keys;
    }

    // Receive VizBroadcastSyncSettings
    vizProtobufferMessage::VizBroadcastSyncSettings* broadcastSyncSettings = msgRecv.mutable_broadcastsyncsettings();

    // Iterate through VizEventReply objects
    for (int i = 0; i < msgRecv.replies_size(); i++) {
        const vizProtobufferMessage::VizEventReply& reply = msgRecv.replies(i);

        // Create EventReply containers and pack into userInputMsg
        VizEventReply eventReply;
        eventReply.eventHandlerID = reply.eventhandlerid();
        eventReply.reply = reply.reply();
        eventReply.eventHandlerDestroyed = reply.eventhandlerdestroyed();
        outMsgBuffer.vizEventReplies.push_back(eventReply);

        // Populate VizEventReply in VizBroadcastSyncSettings
        vizProtobufferMessage::VizEventReply* broadcastReply = broadcastSyncSettings->add_dialogevents();
        broadcastReply->set_eventhandlerid(eventReply.eventHandlerID);
        broadcastReply->set_reply(eventReply.reply);
        broadcastReply->set_eventhandlerdestroyed(eventReply.eventHandlerDestroyed);
    }

    // Serialize and send broadcast synchronization settings
    const size_t syncByteCount = broadcastSyncSettings->ByteSizeLong();

    // Serialize if in broadcastStream mode
    if (syncByteCount > 0 && this->broadcastStream) {
        std::string serializedSyncSettings;
        if (!broadcastSyncSettings->SerializeToString(&serializedSyncSettings)) {
            bskLogger.bskError("Could not serialize Vizard SYNC_SETTINGS for %s.", this->broadcastEndpoint.c_str());
        }
        this->broadcast("SYNC_SETTINGS", serializedSyncSettings);
    }

    this->userInputMsg.write(&outMsgBuffer, this->moduleID, CurrentSimNanos);
}

/*! Requests an image from Vizard and stores it in the image output message
 */
void VizInterface::requestImage(size_t camCounter, uint64_t CurrentSimNanos)
{
    this->sendRequest("REQUEST_IMAGE_" + std::to_string(this->cameraConfigBuffers[camCounter].cameraID));

    ZmqMessage length;
    ZmqMessage image;
    if (!length.isInitialized() || !image.isInitialized()) {
        this->requestError("Failed to initialize the Vizard image response.");
    }
    this->receiveReply(length.get());
    if (length.size() != sizeof(uint32_t) || !length.hasMore()) {
        this->requestError("Invalid Vizard image reply. Expected a four-byte length followed by image data.");
    }
    this->receiveReply(image.get());
    if (image.hasMore()) {
        this->requestError("Invalid Vizard image reply. Unexpected frame after the image data.");
    }

    const auto* bytes = static_cast<const uint8_t*>(length.data());
    const uint32_t imageBufferLengthUnsigned = (static_cast<uint32_t>(bytes[0]) << 24) |
                                               (static_cast<uint32_t>(bytes[1]) << 16) |
                                               (static_cast<uint32_t>(bytes[2]) << 8) | bytes[3];
    if (imageBufferLengthUnsigned == 0 ||
        imageBufferLengthUnsigned > static_cast<uint32_t>(std::numeric_limits<int32_t>::max()) ||
        static_cast<size_t>(imageBufferLengthUnsigned) != image.size()) {
        this->requestError("Invalid Vizard image response buffer length.");
    }
    const int32_t imageBufferLength = static_cast<int32_t>(imageBufferLengthUnsigned);
    const size_t imageBufferSize = static_cast<size_t>(imageBufferLengthUnsigned);

    // Keep the published frame alive until its replacement has been received, copied and published.
    std::unique_ptr<void, decltype(&std::free)> replacement(std::malloc(imageBufferSize), &std::free);
    if (!replacement) {
        this->requestError("Vizard image response buffer allocation failed.");
    }
    std::memcpy(replacement.get(), image.data(), imageBufferSize);

    /*! -- Write out the image information to the Image message */
    CameraImageMsgPayload imageData = {};
    imageData.timeTag = CurrentSimNanos;
    imageData.valid = 1;
    imageData.imagePointer = replacement.get();
    imageData.imageBufferLength = imageBufferLength;
    imageData.cameraID = this->cameraConfigBuffers[camCounter].cameraID;
    imageData.imageType = 4;
    this->opnavImageOutMsgs[camCounter]->write(&imageData, this->moduleID, CurrentSimNanos);
    std::free(this->bskImagePtrs[camCounter]);
    this->bskImagePtrs[camCounter] = replacement.release();
}
