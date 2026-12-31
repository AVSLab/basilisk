
# ISC License
#
# Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.


import inspect
import os

import pytest

#
# Spice Unit Test
#
# Purpose:  Test the proper function of the Spice Ephemeris module.
#           Compare the simulated states with independently evaluated
#           JPL DE442 positions at several times of year.
# Author:   Thibaud Teil
# Creation Date:  Dec. 20, 2016
#

filename = inspect.getframeinfo(inspect.currentframe()).filename
path = os.path.dirname(os.path.abspath(filename))
from Basilisk import __path__
bskPath = __path__[0]


import datetime
from Basilisk.utilities import simHelpers
from Basilisk.utilities import SimulationBaseClass
import numpy
from Basilisk.simulation import spiceInterface
from Basilisk.utilities import macros
import matplotlib.pyplot as plt


# Geometric J2000 positions relative to the solar system barycenter [km].
# Evaluate the DE442 type 2 Chebyshev records at each TDB epoch plus 60 s.
# The vectors are Mars barycenter (4), Earth (3 + 399 relative to 3) and Sun (10).
SPICE_CASES = [
    (
        "2015 February 10, 00:00:00.0 TDB", "02/10/15",
        [2.049282724180652e+08, 4.654546250342435e+07, 1.580778356664051e+07],
        [-1.137791742547978e+08, 8.569003719463076e+07, 3.712507468111702e+07],
        [4.479266587729966e+05, -7.952456177717613e+04, -5.745994421251283e+04],
        False,
    ),
    (
        "2015 February 20, 00:00:00.0 TDB", "02/20/15",
        [1.997779120140440e+08, 6.636504433361116e+07, 2.503734130878143e+07],
        [-1.286637462078427e+08, 6.611152266280071e+07, 2.863735953737444e+07],
        [4.534186635329917e+05, -7.184952680266280e+04, -5.428398582629168e+04],
        False,
    ),
    (
        "2015 April 10, 00:00:00.0 TDB", "04/10/15",
        [1.468462758554306e+08, 1.502908545772119e+08, 6.495986435482295e+07],
        [-1.406809815994282e+08, -4.615000895542405e+07, -2.003047474126127e+07],
        [4.785701370681770e+05, -3.288178699849729e+04, -3.809945004966104e+04],
        False,
    ),
    (
        "2015 April 20, 00:00:00.0 TDB", "04/20/15",
        [1.313858393833890e+08, 1.637422393661911e+08, 7.154683197404090e+07],
        [-1.304373184424981e+08, -6.769920852032933e+07, -2.937179793278484e+07],
        [4.833116768442972e+05, -2.466490858952963e+04, -3.467338967801203e+04],
        False,
    ),
    (
        "2015 June 10, 00:00:00.0 TDB", "06/10/15",
        [3.777067584152713e+07, 2.080046232155218e+08, 9.437503742391287e+07],
        [-2.946795313270383e+07, -1.365779683707819e+08, -5.923299921140328e+07],
        [5.050999766094686e+05, 1.832347462804020e+04, -1.665838146301051e+04],
        False,
    ),
    (
        "2015 June 20, 00:00:00.0 TDB", "06/20/15",
        [1.778735159291763e+07, 2.116712286673231e+08, 9.659607872942734e+07],
        [-4.338160855940773e+06, -1.393744183566977e+08, -6.044500344618121e+07],
        [5.089066256998879e+05, 2.689581470331559e+04, -1.305126736769075e+04],
        False,
    ),
    (
        "2015 August 10, 00:00:00.0 TDB", "08/10/15",
        [-8.302876991283290e+07, 2.053383773877706e+08, 9.641191922674994e+07],
        [1.111972058537934e+08, -9.507065373861833e+07, -4.123958169678792e+07],
        [5.262880302148018e+05, 7.109097659694284e+04, 5.598703856288008e+03],
        False,
    ),
    (
        "2015 August 20, 00:00:00.0 TDB", "08/20/15",
        [-1.015603190024835e+08, 1.994876644389526e+08, 9.422840738328925e+07],
        [1.267318463937348e+08, -7.664284573971131e+07, -3.325170773096117e+07],
        [5.293297484586363e+05, 7.984945084475240e+04, 9.304654354387232e+03],
        False,
    ),
    (
        "2015 October 10, 00:00:00.0 TDB", "10/10/15",
        [-1.828945533499450e+08, 1.498117139805177e+08, 7.363786140137543e+07],
        [1.440635446973973e+08, 3.827069756237555e+07, 1.656440421652697e+07],
        [5.432198239910933e+05, 1.251248563849450e+05, 2.849719657068951e+04],
        False,
    ),
    (
        "2015 October 20, 00:00:00.0 TDB", "10/20/15",
        [-1.955686905059818e+08, 1.367529614060733e+08, 6.799005855173041e+07],
        [1.343848748328748e+08, 6.019972698314051e+07, 2.607024332786459e+07],
        [5.456268610793045e+05, 1.341679843061682e+05, 3.233904178554243e+04],
        False,
    ),
    (
        "2015 December 10, 00:00:00.0 TDB", "12/10/15",
        [-2.392023562057033e+08, 5.847868375461768e+07, 3.326431010504606e+07],
        [3.277134737944606e+07, 1.320955583912788e+08, 5.723804618149102e+07],
        [5.558536826953045e+05, 1.812794510931011e+05, 5.242702964612569e+04],
        False,
    ),
    (
        "2015 December 20, 00:00:00.0 TDB", "12/20/15",
        [-2.432533705281376e+08, 4.156070561466516e+07, 2.561356722506509e+07],
        [6.866027787436713e+06, 1.351080124522588e+08, 5.854460443155805e+07],
        [5.574108751444576e+05, 1.906868377205816e+05, 5.645264169170197e+04],
        False,
    ),
    (
        "2016 February 10, 00:00:00.0 TDB", "02/10/16",
        [-2.385500387338497e+08, -4.818716002088217e+07, -1.567984222513811e+07],
        [-1.132505672443284e+08, 8.647178979281016e+07, 3.746046690939432e+07],
        [5.628957430396699e+05, 2.402121419043397e+05, 7.772507906734162e+04],
        False,
    ),
    (
        "2016 February 20, 00:00:00.0 TDB", "02/20/16",
        [-2.326190697503113e+08, -6.493604955026856e+07, -2.352251288657590e+07],
        [-1.282198298458038e+08, 6.695028766824678e+07, 2.899822394223846e+07],
        [5.634333453402922e+05, 2.497976191608580e+05, 8.185675062795580e+04],
        False,
    ),
    (
        "2016 April 10, 00:00:00.0 TDB", "04/10/16",
        [-1.795929161906374e+08, -1.395103285362053e+08, -5.916067545366535e+07],
        [-1.399774677075105e+08, -4.749130897383086e+07, -2.061332086395423e+07],
        [5.638629778875704e+05, 2.977286359463681e+05, 1.025578723938197e+05],
        False,
    ),
    (
        "2016 April 20, 00:00:00.0 TDB", "04/20/16",
        [-1.646489293496951e+08, -1.517361596126913e+08, -6.517204752776735e+07],
        [-1.294311270247353e+08, -6.890090024304748e+07, -2.989515881622320e+07],
        [5.635278325603837e+05, 3.073213127450547e+05, 1.067087076273317e+05],
        False,
    ),
    (
        "2016 June 10, 00:00:00.0 TDB", "06/10/16",
        [-7.085686018753505e+07, -1.933788757061817e+08, -8.680583427162309e+07],
        [-2.756188746849614e+07, -1.365893282432135e+08, -5.923889280751069e+07],
        [5.596423343845718e+05, 3.562843300489618e+05, 1.279417560450537e+05],
        False,
    ),
    (
        "2016 June 20, 00:00:00.0 TDB", "06/20/16",
        [-4.994087588822876e+07, -1.967337085707068e+08, -8.890950537881479e+07],
        [-2.414102944260453e+06, -1.390829079708450e+08, -6.032063247565079e+07],
        [5.584535201969941e+05, 3.658934263326871e+05, 1.321181738842735e+05],
        False,
    ),
    (
        "2016 August 10, 00:00:00.0 TDB", "08/10/16",
        [5.965885143755704e+07, -1.851251676431614e+08, -8.654489761315794e+07],
        [1.124872570932965e+08, -9.344414931675139e+07, -4.053622127136103e+07],
        [5.500407648227977e+05, 4.149057055919942e+05, 1.534951061829287e+05],
        False,
    ),
    (
        "2016 August 20, 00:00:00.0 TDB", "08/20/16",
        [8.021889245801774e+07, -1.770524019793989e+08, -8.339738301046643e+07],
        [1.277515642558148e+08, -7.484366429557329e+07, -3.247233228030105e+07],
        [5.479079023447686e+05, 4.244730959848064e+05, 1.576842273217209e+05],
        False,
    ),
    (
        "2016 October 10, 00:00:00.0 TDB", "10/10/16",
        [1.674990161936288e+08, -1.090427652711769e+08, -5.456038845229813e+07],
        [1.434718722875730e+08, 4.029382735285959e+07, 1.744056795678623e+07],
        [5.347724447291332e+05, 4.727517521189243e+05, 1.788914964874814e+05],
        False,
    ),
    (
        "2016 October 20, 00:00:00.0 TDB", "10/20/16",
        [1.797013883896729e+08, -9.133808199464658e+07, -4.676932526404214e+07],
        [1.334882549026861e+08, 6.209913195047317e+07, 2.689423328576541e+07],
        [5.317861673669771e+05, 4.821137182855705e+05, 1.830168802832388e+05],
        False,
    ),
    (
        "2016 December 10, 00:00:00.0 TDB", "12/10/16",
        [2.087369765934283e+08, 1.035898434801296e+07, -9.084037253773622e+05],
        [3.082298224782683e+07, 1.328026509394434e+08, 5.754559043649320e+07],
        [5.146723292764084e+05, 5.293482898454866e+05, 2.038782976104461e+05],
        False,
    ),
    (
        "2016 December 20, 00:00:00.0 TDB", "12/20/16",
        [2.075410116729555e+08, 3.092168501550764e+07, 8.555247629226660e+06],
        [4.885314485932542e+06, 1.355124748552549e+08, 5.872015644933839e+07],
        [5.109667361391471e+05, 5.385391582198882e+05, 2.079447183246848e+05],
        True,
    ),
]


@pytest.fixture(scope="module")
def position_errors(show_plots):
    """Render the report only when all epochs were run in this process."""
    errors = {}
    yield errors
    if len(errors) != len(SPICE_CASES):
        return

    dates = [case[1] for case in SPICE_CASES]
    values = numpy.array([errors[date] for date in dates]) * 1e3  # [mm]
    fig, ax = plt.subplots(figsize=(9, 4), constrained_layout=True)
    for column, (name, marker) in enumerate(zip(("Earth", "Mars barycenter", "Sun"), ("o", "^", "s"))):
        ax.plot(values[:, column], marker=marker, label=name, linewidth=1, markersize=4)
    ax.set_xticks(range(len(dates)), dates, rotation=55, ha="right")
    ax.set_yscale("symlog", linthresh=1e-4)  # [mm]
    ax.set_ylim(0.0, 100.0)  # [mm]
    ax.set_ylabel("Position error [mm]")
    ax.grid(axis="y", alpha=0.3)
    ax.legend(loc="upper left", ncols=3)
    simHelpers.writeFigureLaTeX(
        "EphemDE442", "Position errors relative to DE442 after 60 seconds.",
        plt, r"width=\textwidth", path,
    )
    if show_plots:
        plt.show()
    plt.close(fig)


@pytest.mark.parametrize("DateSpice, DatePlot, MarsTruthPos, EarthTruthPos, SunTruthPos, useMsg", SPICE_CASES)
def test_unitSpice(position_errors, show_plots, DateSpice, DatePlot, MarsTruthPos, EarthTruthPos,
                   SunTruthPos, useMsg):
    """Check timekeeping and geometric DE442 positions over a one-minute simulation."""
    # each test method requires a single assert method to be called
    [testResults, testMessage] = unitSpice(position_errors, show_plots, DateSpice, DatePlot, MarsTruthPos,
                                           EarthTruthPos, SunTruthPos, useMsg)
    assert testResults < 1, testMessage


# Run unit test
def unitSpice(position_errors, show_plots, DateSpice, DatePlot, MarsTruthPos, EarthTruthPos, SunTruthPos, useMsg):
    testFailCount = 0  # zero unit test result counter
    testMessages = []  # create empty array to store test log messages

    # Create a sim module as an empty container
    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)

    # Create a sim module as an empty container
    TotalSim = SimulationBaseClass.SimBaseClass()

    DynUnitTestProc = TotalSim.CreateNewProcess(unitProcessName)
    # create the dynamics task and specify the integration update time
    DynUnitTestProc.addTask(TotalSim.CreateNewTask(unitTaskName, macros.sec2nano(0.1)))

    # Initialize the spice modules that we are using.
    SpiceObject = spiceInterface.SpiceInterface()
    SpiceObject.ModelTag = "SpiceInterfaceData"
    SpiceObject.SPICEDataPath = bskPath + '/supportData/EphemerisData/'
    planetNames = ["earth", "mars barycenter", "sun"]
    SpiceObject.addPlanetNames(spiceInterface.StringVector(planetNames))
    SpiceObject.UTCCalInit = DateSpice

    if useMsg:      # in this case check that the planet frame names can be set as well
        planetFrames = []
        for planet in planetNames:
            planetFrames.append("IAU_" + planet)
        planetFrames[1] = ""    # testing that default IAU values are used here
        SpiceObject.planetFrames = spiceInterface.StringVector(planetFrames)

    TotalSim.AddModelToTask(unitTaskName, SpiceObject)

    if useMsg:
        epochMsg = simHelpers.timeStringToGregorianUTCMsg(DateSpice)
        SpiceObject.epochInMsg.subscribeTo(epochMsg)

        # The following value is set, but should not be used by the module.  This checks that the above
        # epoch message over-rules any info set in this variable.
        SpiceObject.UTCCalInit = "1990 February 10, 00:00:00.0 TDB"

    spiceObjectLog = SpiceObject.logger(["GPSSeconds", "J2000Current", "julianDateCurrent", "GPSWeek"])
    TotalSim.AddModelToTask(unitTaskName, spiceObjectLog)

    # Configure simulation
    TotalSim.ConfigureStopTime(int(60.0 * 1E9))

    # Execute simulation
    TotalSim.InitializeSimulation()
    TotalSim.ExecuteSimulation()

    # Get the logged variables (GPS seconds, Julian Date)
    DataGPSSec = simHelpers.addTimeColumn(spiceObjectLog.times(), spiceObjectLog.GPSSeconds)
    DataJD = simHelpers.addTimeColumn(spiceObjectLog.times(), spiceObjectLog.julianDateCurrent)

    # Get parametrized date from DatePlot
    year = "".join(("20", DatePlot[6:8]))
    date = datetime.datetime( int(year), int(DatePlot[0:2]), int(DatePlot[3:5]))

    # Get the GPS time
    date2 = datetime.datetime(1980, 0o1, 6)  # Start of GPS time
    timeDiff = date-date2  # Time in days since GPS time
    GPSTimeSeconds = timeDiff.days*86400

    # Get the Julian day
    JulianStartDate = date.toordinal()+1721424.5

    #
    # Begin testing module results to truth values
    #

    # Truth values
    # For Time delta check
    GPSRow = DataGPSSec[0, :]
    InitDiff = GPSRow[1] - GPSRow[0] * 1.0E-9
    i = 1

    # Compare the GPS seconds values
    AllowTolerance = 1E-6
    while i < DataGPSSec.shape[0]:
        if date.isoweekday() == 7:  # Skip test on Sundays, because it's the end of a GPS week (seconds go to zero)
            i += 1
        else:
            GPSRow = DataGPSSec[i, :]
            CurrDiff = GPSRow[1] - GPSRow[0] * 1.0E-9
            if abs(CurrDiff - InitDiff) > AllowTolerance:
                testFailCount += 1
                testMessages.append("FAILED: Time delta check failed with difference of: %(DiffVal)f \n"% \
                                {"DiffVal": CurrDiff - InitDiff})
            i += 1

    # Truth values
    # For absolute GPS time check
    if date > datetime.datetime(2015, 0o6, 30):  # Taking into account the extra leap second added on 6/30/2015
        GPSEndTime = GPSTimeSeconds + 17 + 60.0 - 68.184  # 17 GPS skip seconds passed that date
    else:
        GPSEndTime = GPSTimeSeconds + 16 + 60.0 - 67.184  # 16 GPS skip seconds before
    # GPS time is atomic time, so remove the periodic TDB - TT term of the SPICE leap seconds kernel
    ETEnd = (date - datetime.datetime(2000, 1, 1, 12)).total_seconds() + 60.0  # [s] TDB past J2000
    meanAnomaly = 6.239996 + 1.99096871E-7*ETEnd  # [rad] Earth-Moon barycenter mean anomaly
    eccentricAnomaly = meanAnomaly + 1.671E-2*numpy.sin(meanAnomaly)  # [rad]
    GPSEndTime -= 1.657E-3*numpy.sin(eccentricAnomaly)  # [s]

    GPSWeek = int(GPSEndTime / (86400 * 7))
    GPSSecondAssumed = GPSEndTime - GPSWeek * 86400 * 7
    GPSSecDiff = abs(GPSRow[1] - GPSSecondAssumed)

    # TestResults['GPSAbsTimeCheck'] = True
    AllowTolerance = 1E-4
    if useMsg:
        AllowTolerance = 2E-2
    # Skip test days that are Sunday because of the end of a GPS week
    if date.isoweekday() != 7 and GPSSecDiff > AllowTolerance:
        testFailCount += 1
        testMessages.append("FAILED: Absolute GPS time check failed with difference of: %(DiffVal)f \n" % \
                            {"DiffVal": GPSSecDiff})

    # Truth values
    # For absolute Julian date time check
    if date>datetime.datetime(2015, 0o6, 30):  # Taking into account the extra leap second added on 6/30/2015
        JDEndTime = JulianStartDate + 0.0006944440 - 68.184 / 86400
    else:
        JDEndTime = JulianStartDate + 0.0006944440 - 67.184 / 86400

    # Simulated values
    JDEndSim = DataJD[i - 1, 1]
    JDTimeErrorAllow = 0.1 / (24.0 * 3600.0)
    if abs(JDEndSim - JDEndTime) > JDTimeErrorAllow:
        testFailCount += 1
        testMessages.append("FAILED: Absolute Julian Date time check failed with difference of: %(DiffVal)f \n" % \
                            {"DiffVal": abs(JDEndSim - JDEndTime)})

    # The epoch message rounds UTC to microseconds before conversion back to TDB.
    tolerance = 0.1 if useMsg else 0.001  # [m]
    truth = numpy.array([EarthTruthPos, MarsTruthPos, SunTruthPos]) * 1e3  # [m]
    positions = numpy.array([output.read().PositionVector for output in SpiceObject.planetStateOutMsgs])
    errors = numpy.linalg.norm(positions - truth, axis=1)  # [m]
    position_errors[DatePlot] = errors
    for name, error in zip(planetNames, errors):
        if not error <= tolerance:
            testFailCount += 1
            testMessages.append(f"{name} position error {error:.6g} m exceeds {tolerance} m")

    if date == datetime.datetime(2016,12,20): # Only test the false files on the last test

        # Test non existing directory
        SpiceObject.SPICEDataPath = "ADirectoryThatDoesntreallyexist"
        SpiceObject.SPICELoaded = False

        # TotalSim.ConfigureStopTime(int(1E9)) #Uncomment these 3 lines to test false directory
        # TotalSim.InitializeSimulation()
        # TotalSim.ExecuteSimulation()

        # Test overly long planet name
        SpiceObject.SPICEDataPath = ""
        SpiceObject.SPICELoaded = False
        # Uncomment these 4 lines to test false planet names
        # SpiceObject.addPlanetNames(spiceInterface.StringVector(["earth", "mars", "sun",
        #                                                     "thisisaplanetthatisntreallyanythingbutIneedthenametobesolongthatIhitaninvalidconditioninmycode"]))
        # TotalSim.ConfigureStopTime(int(1E9))
        # TotalSim.InitializeSimulation()
        # TotalSim.ExecuteSimulation()

    # print out success message if no error were found
    if testFailCount == 0:
        print(" \n PASSED ")

    # each test method requires a single assert method to be called
    # this check below just makes sure no sub-test failures were found
    return [testFailCount, ''.join(testMessages)]

def test_59_999999_second_epoch():
    """
    Unit test added to reproduce issue #690
    """
    DateSpice = "2015 February 10, 00:00:59.999999 UTC"

    # Create a sim module as an empty container
    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)

    # Create a sim module as an empty container
    TotalSim = SimulationBaseClass.SimBaseClass()

    DynUnitTestProc = TotalSim.CreateNewProcess(unitProcessName)
    # create the dynamics task and specify the integration update time
    DynUnitTestProc.addTask(TotalSim.CreateNewTask(unitTaskName, macros.sec2nano(0.1)))

    # Initialize the spice modules that we are using.
    SpiceObject = spiceInterface.SpiceInterface()
    SpiceObject.ModelTag = "SpiceInterfaceData"
    SpiceObject.SPICEDataPath = bskPath + '/supportData/EphemerisData/'

    TotalSim.AddModelToTask(unitTaskName, SpiceObject)

    epochMsg = simHelpers.timeStringToGregorianUTCMsg(DateSpice)
    SpiceObject.epochInMsg.subscribeTo(epochMsg)

    # Configure simulation
    TotalSim.ConfigureStopTime(int(60.0 * 1E9))

    # Execute simulation
    TotalSim.InitializeSimulation()
    TotalSim.ExecuteSimulation()

    print(SpiceObject.UTCCalInit)
    assert(SpiceObject.UTCCalInit[-15:] == "59.999999 (UTC)")

if __name__ == "__main__":
    test_unitSpice({}, True, *SPICE_CASES[0][:-1], useMsg=True)
