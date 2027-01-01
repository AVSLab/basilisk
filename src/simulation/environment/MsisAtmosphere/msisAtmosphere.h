/*
 ISC License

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

#ifndef MSIS_ATMOSPHERE_H
#define MSIS_ATMOSPHERE_H

#include "architecture/_GeneralModuleFiles/sys_model.h"
#include <Eigen/Dense>
#include <cstdint>
#include <string>
#include <time.h>
#include <vector>

#include "simulation/environment/_GeneralModuleFiles/atmosphereBase.h"

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/AtmoPropsMsgPayload.h"
#include "architecture/msgPayloadDefC/SwDataMsgPayload.h"
#include "architecture/utilities/bskLogging.h"

#include "nrlmsise-00.h"

/*! @brief MSIS atmosphere model */
class MsisAtmosphere : public AtmosphereBase
{
  public:
    MsisAtmosphere();
    ~MsisAtmosphere();
    void setUseApparentSolarTime(bool useApparent);
    bool getUseApparentSolarTime() const;
    void setUseApHistory(bool useHistory);
    bool getUseApHistory() const;

  private:
    void customWriteMessages(uint64_t CurrentClock);
    bool customReadMessages();
    void customReset(uint64_t CurrentClock);
    bool ReadInputs();
    void updateInputParams();
    void updateSwIndices();
    void evaluateAtmosphereModel(AtmoPropsMsgPayload* msg, double currentTime);
    void customSetEpochFromVariable();
    double equationOfTime(int year, int dayOfYear, double secondOfDay);

  public:
    std::vector<ReadFunctor<SwDataMsgPayload>> swDataInMsgs; //!< Vector of space weather input message names
    int epochDoy;                                            //!< [day] Day-of-Year at epoch
    BSKLogger bskLogger;                                     //!< -- BSK Logging

  private:
    Eigen::Vector3d currentLLA; //!< [-] Container for local Latitude, Longitude, Altitude geodetic position; units are
                                //!< rad and km respectively.
    std::vector<SwDataMsgPayload> swDataList; //!< Vector of space weather messages

    // NRLMSISE-00 Specific attributes
    nrlmsise_input msisInput;   //!< Struct containing NRLMSISE-00 input values; see their doc for details.
    nrlmsise_output msisOutput; //!< Struct containing NRLMSISE-00 output values; see their doc for details.
    nrlmsise_flags msisFlags;
    ap_array aph;
    double ap;
    double f107;
    double f107A;
    bool useApparentSolarTime =
        false; //!< [-] if true the local solar time input is the apparent solar time, otherwise the mean solar time
    bool useApHistory =
        false; //!< [-] if true NRLMSISE-00 uses the 3-hour Ap history (switch 9 set to -1), otherwise the daily Ap
};

#endif /* MSIS_ATMOSPHERE_H */
