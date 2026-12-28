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

#ifndef VIZ_INTERFACE_H
#define VIZ_INTERFACE_H

#include "utilities/vizProtobuffer/vizMessage.pb.h"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <zmq.h>

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include "simulation/vizard/_GeneralModuleFiles/vizStructures.h"

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/CameraConfigMsgPayload.h"
#include "architecture/msgPayloadDefC/CameraImageMsgPayload.h"
#include "architecture/msgPayloadDefC/EpochMsgPayload.h"
#include "architecture/msgPayloadDefC/RWSpeedMsgPayload.h"
#include "architecture/msgPayloadDefC/SpicePlanetStateMsgPayload.h"
#include "architecture/msgPayloadDefCpp/VizUserInputMsgPayload.h"

#include "architecture/utilities/bskLogging.h"
#include "architecture/utilities/simDefinitions.h"

#define VIZ_MAX_SIZE 100000

/*! Defines a data structure for the spacecraft state messages and ID's.
 */
class VizInterface : public SysModel
{
  public:
    VizInterface();
    ~VizInterface() override;
    void Reset(uint64_t CurrentSimNanos) override;
    void UpdateState(uint64_t CurrentSimNanos) override;
    /** @brief Validate the first PONG and queue the next PING for the first simulation exchange.
     *  @param timeoutMs Maximum wait in milliseconds. Zero polls and -1 waits up to the active deadlines.
     *  @return True after the first valid PONG, or false when the poll or caller deadline expires.
     *  @throws BasiliskError If startup times out or the peer returns an invalid reply.
     */
    bool waitForConnection(int timeoutMs);
    /** @brief Set a shared deadline for the pending handshake and subsequent two-way simulation messages.
     *  @param timeoutMs Wall-clock milliseconds from this call. Use -1 to remove this additional limit.
     */
    void setCommunicationDeadline(int timeoutMs);
    /** @brief Release all sockets and discard any pending handshake. Safe to call repeatedly. */
    void closeConnection();
    void ReadBSKMessages();
    void WriteProtobuffer(uint64_t CurrentSimNanos);
    void addCamMsgToModule(Message<CameraConfigMsgPayload>* tmpMsg);

  public:
    std::vector<VizSpacecraftData> scData;                            //!< vector of spacecraft data containers
    std::vector<ReadFunctor<SpicePlanetStateMsgPayload>> spiceInMsgs; //!< vector of input messages of planet Spice data
    std::vector<LocationPbMsg> locations;                             //!< vector of ground or spacecraft locations
    std::vector<QuadMap*> quadMaps;                                   //!< vector of QuadMap regions
    std::vector<GravBodyInfo> gravBodyInformation;                    //!< vector of gravitational body info
    std::vector<Message<CameraImageMsgPayload>*>
        opnavImageOutMsgs; //!< vector of vizard instrument camera output messages
    bool saveFile;         //!< [Bool] Set True if Vizard should save a file of the data.

    bool liveStream;               //!< [Bool] Set True if Vizard should receive a live stream of BSK data.
    bool broadcastStream;          //!< [Bool] Set True if messages should be broadcast for listener Vizards to pick up.
    bool noDisplay;                //!< [Bool] Set True if Vizard should run performance opNav (no Vizard display)
    bool deferConnection = false;  //!< Let the caller finish the handshake with waitForConnection() after Reset.
    int startupTimeoutMs = 30000;  //!< [ms] Maximum time from connection setup through the first acknowledged scene.
    int headlessTimeoutMs = 30000; //!< [ms] Maximum time per subsequent headless request and reply.
    bool saveCameraImagesInVizard = false; //!< Forward instrument camera intervals for periodic Vizard screenshots.

    std::vector<void*> bskImagePtrs; /*!< [RUN] vector of permanent pointers for the images to be used in BSK
                                          without relying on ZMQ because ZMQ will free it (whenever, who knows) */

    std::vector<ReadFunctor<CameraConfigMsgPayload>> cameraConfInMsgs; //!< vector of incoming camera data messages
    std::vector<MsgCurrStatus> cameraConfMsgStatus;                    //!< vector of msg status of incoming camera data
    std::vector<CameraConfigMsgPayload> cameraConfigBuffers;           //!< vector of Camera config buffers

    int64_t FrameNumber;          //!< Number of frames that have been updated for TimeStamp message
    std::string protoFilename;    //!< Filename for where to save the protobuff message
    VizSettings settings;         //!< container for the Viz settings that can be specified from BSK
    LiveVizSettings liveSettings; //!< container for Viz settings that are updated on each time step
    std::vector<VizEventDialog*> vizEventDialogs = {}; //!< vector of dialog boxes to show

    std::string reqComProtocol;              //!< Communication protocol to use when connecting to 2-way Vizard
    std::string reqComAddress;               //!< Communication address to use when connecting to 2-way Vizard
    std::string reqPortNumber;               //!< Communication port number to use when connecting to 2-way Vizard
    std::string pubComProtocol;              //!< Communication protocol to use when connecting to broadcast Vizard
    std::string pubComAddress;               //!< Communication address to use when connecting to broadcast Vizard
    std::string pubPortNumber;               //!< Communication port number to use when connecting to broadcast Vizard
    double broadcastSettingsSendDelay;       //!< Real-time delay between sending Viz settings to broadcast socket
    ReadFunctor<EpochMsgPayload> epochInMsg; //!< simulation epoch date/time input msg
    MsgCurrStatus epochMsgStatus;            //!< ID of the epoch msg
    EpochMsgPayload epochMsgBuffer;          //!< epoch msg data

    Message<VizUserInputMsgPayload> userInputMsg; //!< User input from Vizard

    BSKLogger bskLogger; //!< BSK Logging object

  private:
    using Clock = std::chrono::steady_clock;
    void* context = nullptr;
    void* requesterSocket = nullptr;
    void* disconnectMonitor = nullptr;
    void* publisherSocket = nullptr;
    std::string requestEndpoint;
    std::string broadcastEndpoint;
    std::string requestName;
    bool connectionPending = false;                        //!< The initial PING is awaiting a reply.
    int startupFramesSent = 0;                             //!< Number of acknowledged startup scenes in this session.
    vizProtobufferMessage::VizMessage pendingSceneChanges; //!< Changes recorded between headless exposures.
    Clock::time_point requestDeadline = Clock::time_point::max();
    Clock::time_point communicationDeadline = Clock::time_point::max();

    void openConnections();
    void openRecording();
    void validateSceneInputs();
    void addSceneSetup(vizProtobufferMessage::VizMessage& frame);
    void writeSpriteUpdate(size_t index, vizProtobufferMessage::VizMessage::Spacecraft& output, bool snapshot);
    void rememberBroadcastOverlays(const vizProtobufferMessage::VizMessage& frame);
    void broadcast(const char* topic, const std::string& data);
    void exchangeFrame(const std::string& data, uint64_t currentSimNanos);
    bool pollSocket(short events, int timeoutMs = -1);
    void sendRequest(const std::string& name, const std::string* data = nullptr);
    int receiveReply(zmq_msg_t* frame);
    void receivePong();
    void requestError(const char* reason);

    std::vector<MsgCurrStatus> spiceInMsgStatus;           //!< status of the incoming planets' spice data messages
    std::vector<SpicePlanetStateMsgPayload> spiceMessage;  //!< Spice message copies
    std::ofstream outputStream;                            //!< Output file stream owned by this module
    std::optional<Clock::time_point> lastSettingsSendTime; //!< Empty until this run sends its first setup.
    // Vizard compares the entire legacy sprite string when validating a live setup.
    struct SpriteState
    {
        std::string initial;
        std::optional<std::string> lastPlain;
    };
    std::vector<SpriteState> spriteStates;
    // Latest persistent overlays for subscribers joining an active broadcast.
    std::map<std::string, vizProtobufferMessage::VizMessage::Location> broadcastLocations;
    std::map<int32_t, vizProtobufferMessage::VizMessage::QuadMap> broadcastMaps;

    void receiveUserInput(uint64_t CurrentSimNanos); //!< request user input from Vizard, save as
    void requestImage(size_t camCounter,
                      uint64_t CurrentSimNanos); //!< request image from Vizard and store it in output img msg

    // Public output-message vectors are borrowed views; only these smart pointers own the messages.
    std::vector<std::unique_ptr<Message<CameraImageMsgPayload>>>
        ownedOpnavImageOutMsgs; //!< Storage for opnavImageOutMsgs.
};

#endif /* VIZ_INTERFACE_H */
