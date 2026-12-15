# ISC License
#
# Copyright (c) 2024, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

#
#   Unit Test Script
#   Module Name:        constraintEffector
#   Author:             Ananya Kodukula
#   Creation Date:      July 19, 2024
#

import inspect
import os
import pytest
import matplotlib.pyplot as plt
import numpy as np
from collections import namedtuple
from contextlib import nullcontext

from Basilisk.utilities import (
    SimulationBaseClass,
    orbitalMotion,
    macros,
    RigidBodyKinematics,
)
from Basilisk.simulation import spacecraft, constraintDynamicEffector, gravityEffector, svIntegrators
from Basilisk.simulation import spinningBodyOneDOFStateEffector
from Basilisk.architecture import messaging
from Basilisk.architecture.bskLogging import BasiliskError

# uncomment this line if this test is to be skipped in the global unit test run, adjust message as needed
# @pytest.mark.skipif(conditionstring)
# uncomment this line if this test has an expected failure, adjust message as needed
# @pytest.mark.xfail()

@pytest.mark.parametrize("CutOffFreq,useConstEffector",[
    (0.1,0), #Constraint Dynamic effector not connected
    (0.1,1), #Constraint Dynamic effector connected
    (0.1,-1), #Constraint Dynamic effector default state (connected)
    (-1,1), # Negative Cut off frequency test
    (0,1)]) #Zero cut off frequency test

def test_constraintEffectorAllCases(show_plots,CutOffFreq,useConstEffector):
    r"""Module Unit Test
    **Validation Test Description**

    This unit test sets up two spacecraft connected by a holonomic constraint effector acting as a physical connection
    between them. The two spacecraft are set up with an identical mass and symmetrical inertias. We test the on/off input
    message used to toggle the status of the holonomic constraint effector, along with the default
    case. We test the output message of the module, namely the constraint forces and torques acting on both spacecraft. Along
    with this we also test the low pass filter used to filter the ouptut messsage parameters.

    **Description of the test**

    In order to verify the values of the output message, we simulate the scenario and then mimic it in Python using the same
    parameters and compare the resulting values. The default status of the dynamic effector is ON. To verify the on/off
    status of the dynamic effector, we check that the output message parameters are equal to 0 if the effector is OFF or
    is approximately equal to the values calculated in Python if the effector is ON.

    To verify the filtering, we employ a similar approach of simulating the scenario and mimicing it in Python. If the cut-off
    frequency supplied is 0, there is no filtering. If it is negative, an error message is thrown and no filtering is performed.
    If it is positive, then we perform a low-pass filtering of the constraint forces and torques using a second-order low pass
    filter, to provide the corresponding results.
    """
    expect_error = CutOffFreq <= 0
    with pytest.raises(BasiliskError) if expect_error else nullcontext():
        run_test(show_plots, CutOffFreq, useConstEffector)


def run_test(show_plots, CutOffFreq, useConstEffector):
    # Create a sim module as an empty container
    unitTestSim = SimulationBaseClass.SimBaseClass()

    # Create test thread
    unitTaskName = "unitTask"  # arbitrary name (don't change)
    unitProcessName = "TestProcess"  # arbitrary name (don't change)
    testProcessRate = macros.sec2nano(0.001)  # update process rate update time
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    # Create both spacecraft
    scObject1 = spacecraft.Spacecraft()
    scObject1.ModelTag = "spacecraftBody1"
    scObject2 = spacecraft.Spacecraft()
    scObject2.ModelTag = "spacecraftBody2"

    # Set the integrator to RKF45
    integratorObject1 = svIntegrators.svIntegratorRKF45(scObject1)
    scObject1.setIntegrator(integratorObject1)
    # Sync dynamics integration across both spacecraft
    scObject1.syncDynamicsIntegration(scObject2)

    # Define mass properties of the rigid hub of both spacecraft
    scObject1.hub.mHub = 750.0
    scObject1.hub.r_BcB_B = [[0.0], [0.0], [1.0]]
    scObject1.hub.IHubPntBc_B = [[600.0, 0.0, 0.0], [0.0, 600.0, 0.0], [0.0, 0.0, 600.0]]
    scObject2.hub.mHub = 750.0
    scObject2.hub.r_BcB_B = [[0.0], [0.0], [1.0]]
    scObject2.hub.IHubPntBc_B = [[600.0, 0.0, 0.0], [0.0, 600.0, 0.0], [0.0, 0.0, 600.0]]

    # With initial attitudes at zero (B1, B2, and N frames all initially aligned)
    r_B2N_N_0 = np.array([1,1,1])
    rDot_B2N_N = np.array([1,1,1])
    dir = r_B2N_N_0/np.linalg.norm(r_B2N_N_0)
    l = 0.1
    COMoffset = 0.1 # distance from COM to where the arm connects to the spacecraft hub, same for both spacecraft [meters]
    r_P1B1_B1 = np.dot(dir,COMoffset)
    r_P2B2_B2 = np.dot(-dir,COMoffset)
    r_P2P1_B1Init = np.dot(dir,l)
    r_B1N_N_0 = r_B2N_N_0 + r_P2B2_B2 - r_P2P1_B1Init - r_P1B1_B1
    rDot_B1N_N = rDot_B2N_N

    # Compute rotational states
    # let C be the frame at the combined COM of the two vehicles
    r_CN_N = (r_B1N_N_0 * scObject1.hub.mHub + r_B2N_N_0 * scObject2.hub.mHub) / (scObject1.hub.mHub + scObject2.hub.mHub)
    r_B1C_N = r_B1N_N_0 - r_CN_N
    r_B2C_N = r_B2N_N_0 - r_CN_N
    # compute relative velocity due to spin and COM offset
    target_spin = [0.01,0.01,0.01]
    omega_CN_N = np.array(target_spin)
    omega_B1N_B1_0 = omega_CN_N
    omega_B2N_B2_0 = omega_CN_N
    dv_B1C_N = np.cross(omega_CN_N,r_B1C_N)
    dv_B2C_N = np.cross(omega_CN_N,r_B2C_N)
    rDot_B1N_N_0 = rDot_B1N_N + dv_B1C_N
    rDot_B2N_N_0 = rDot_B2N_N + dv_B2C_N

    # Set the initial values for all spacecraft states
    scObject1.hub.r_CN_NInit = r_B1N_N_0
    scObject1.hub.v_CN_NInit = rDot_B1N_N_0
    scObject1.hub.omega_BN_BInit = omega_B1N_B1_0
    scObject2.hub.r_CN_NInit = r_B2N_N_0
    scObject2.hub.v_CN_NInit = rDot_B2N_N_0
    scObject2.hub.omega_BN_BInit = omega_B2N_B2_0

    alpha = 1E3
    beta = 1E3
    k_d = alpha*alpha
    c_d = 2*beta
    wc = CutOffFreq
    h = 1.0
    k = 0.7

    # Create the constraint effector module
    constraintEffector = constraintDynamicEffector.ConstraintDynamicEffector()
    # Set up the constraint effector
    constraintEffector.ModelTag = "constraintEffector"
    constraintEffector.setR_P1B1_B1(r_P1B1_B1)
    constraintEffector.setR_P2B2_B2(r_P2B2_B2)
    constraintEffector.setR_P2P1_B1Init(r_P2P1_B1Init)
    constraintEffector.setAlpha(alpha)
    constraintEffector.setBeta(beta)
    constraintEffector.setFilter_Data(wc,h,k)

    if useConstEffector != -1:
        effectorStatusMsgPayload = messaging.DeviceStatusMsgPayload()
        effectorStatusMsgPayload.deviceStatus = useConstEffector
        effectorStatusMsg = messaging.DeviceStatusMsg().write(effectorStatusMsgPayload)
        constraintEffector.effectorStatusInMsg.subscribeTo(effectorStatusMsg)

    # Add constraints to both spacecraft
    scObject1.addDynamicEffector(constraintEffector)
    scObject2.addDynamicEffector(constraintEffector)

    # Add test module to runtime call list
    unitTestSim.AddModelToTask(unitTaskName, scObject1)
    unitTestSim.AddModelToTask(unitTaskName, scObject2)
    unitTestSim.AddModelToTask(unitTaskName, constraintEffector)


    if useConstEffector==1:
        print("Constraint effector is connected")
    elif useConstEffector==0:
        print("Constraint effector is not connected")
    else:
        print("Default behaviour expected")

    # Record the spacecraft state message
    datLog1 = scObject1.scStateOutMsg.recorder()
    datLog2 = scObject2.scStateOutMsg.recorder()
    dataLog3 = constraintEffector.constraintElements.recorder()
    unitTestSim.AddModelToTask(unitTaskName, datLog1)
    unitTestSim.AddModelToTask(unitTaskName, datLog2)
    unitTestSim.AddModelToTask(unitTaskName, dataLog3)

    # Initialize the simulation
    unitTestSim.InitializeSimulation()

    # Setup and run the simulation
    stopTime = 1
    unitTestSim.ConfigureStopTime(macros.sec2nano(stopTime))
    unitTestSim.ExecuteSimulation()

    # collect the recorded spacecraft states
    constraintTimeData = datLog1.times() * macros.NANO2SEC
    r_B1N_N_hist = datLog1.r_BN_N
    rdot_B1N_N_hist = datLog1.v_BN_N
    sigma_B1N_hist = datLog1.sigma_BN
    omega_B1N_B1_hist = datLog1.omega_BN_B
    r_B2N_N_hist = datLog2.r_BN_N
    rdot_B2N_N_hist = datLog2.v_BN_N
    sigma_B2N_hist = datLog2.sigma_BN
    omega_B2N_B2_hist = datLog2.omega_BN_B

    Fc_N_hist = dataLog3.Fc_N
    L_B1_hist = dataLog3.L1_B1
    L_B2_hist = dataLog3.L2_B2
    psi_N_hist = dataLog3.psi_N
    F_filtered_hist = dataLog3.Fc_mag_filtered
    T1_filtered_hist = dataLog3.L1_mag_filtered
    T2_filtered_hist = dataLog3.L2_mag_filtered

    final_FcN_compare = np.zeros(r_B1N_N_hist.shape)
    final_filtered_FcN_compare = np.zeros(r_B1N_N_hist.shape)
    final_filtered_LB1_compare = np.zeros(r_B1N_N_hist.shape)
    final_filtered_LB2_compare = np.zeros(r_B1N_N_hist.shape)
    final_L_B1_compare = np.zeros(r_B1N_N_hist.shape)
    final_L_B2_compare = np.zeros(r_B1N_N_hist.shape)
    final_psi_compare = np.zeros(r_B1N_N_hist.shape)
    sigma_B2B1 = np.zeros(r_B1N_N_hist.shape)

    if useConstEffector!=0:

    # Compute constraint violations
        check_psi_N = np.empty(r_B1N_N_hist.shape)
        psiPrime_N = np.empty(r_B1N_N_hist.shape)
        force_on_1_N = np.empty(r_B1N_N_hist.shape)
        check_LB1 = np.empty(r_B1N_N_hist.shape)
        check_LB2 = np.empty(r_B1N_N_hist.shape)
        check_filtered_FcN = np.zeros(r_B1N_N_hist.shape[0])
        check_filtered_LB1 = np.zeros(r_B1N_N_hist.shape[0])
        check_filtered_LB2 = np.zeros(r_B1N_N_hist.shape[0])

        for i in range(r_B1N_N_hist.shape[0]):
            dcm_NB1 = np.transpose(RigidBodyKinematics.MRP2C(sigma_B1N_hist[i,:]))
            dcm_B1N = RigidBodyKinematics.MRP2C(sigma_B1N_hist[i,:])
            dcm_B2N = RigidBodyKinematics.MRP2C(sigma_B2N_hist[i,:])
            dcm_NB2 = np.transpose(RigidBodyKinematics.MRP2C(sigma_B2N_hist[i,:]))
            r_P2P1_N = dcm_NB2@r_P2B2_B2+r_B2N_N_hist[i,:]-dcm_NB1@r_P1B1_B1-r_B1N_N_hist[i,:]
            sigma_B2B1[i,:] = RigidBodyKinematics.C2MRP(dcm_B2N@dcm_NB1)
            rDot_P1B1_B1 = np.cross(omega_B1N_B1_hist[i,:],r_P1B1_B1)
            rDot_P2B2_B2 = np.cross(omega_B2N_B2_hist[i,:],r_P2B2_B2)
            rDot_P1N_N = dcm_NB1@rDot_P1B1_B1+rdot_B1N_N_hist[i,:]
            rDot_P2N_N = dcm_NB2@rDot_P2B2_B2+rdot_B2N_N_hist[i,:]
            rDot_P2P1_N = rDot_P2N_N-rDot_P1N_N
            check_psi_N[i,:] = r_P2P1_N - dcm_NB1@r_P2P1_B1Init
            omega_B1N_N = dcm_NB1@omega_B1N_B1_hist[i,:]
            psiPrime_N[i,:] = rDot_P2P1_N - np.cross(omega_B1N_N,r_P2P1_N)
            force_on_1_N[i,:] = k_d*check_psi_N[i,:]+c_d*psiPrime_N[i,:]

            omega_B1N_B2 = dcm_B2N@omega_B1N_N
            omega_B2B1_B2 = omega_B2N_B2_hist[i,:]-omega_B1N_B2
            Fc_B1 = dcm_B1N@force_on_1_N[i,:]
            L_B1_len = np.cross(r_P1B1_B1,Fc_B1)
            Fc_B2 = dcm_B2N@force_on_1_N[i,:]
            L_B2_len = -np.cross(r_P2B2_B2,Fc_B2)
            dcm_B1B2 = dcm_B1N@dcm_NB2
            L_B2_att = -k_d*sigma_B2B1[i,:]-c_d*0.25*RigidBodyKinematics.BmatMRP(sigma_B2B1[i,:])@omega_B2B1_B2
            L_B1_att = -dcm_B1B2@L_B2_att
            check_LB2[i,:] = L_B2_len+L_B2_att
            check_LB1[i,:] = L_B1_len+L_B1_att

        final_psi_compare = np.linalg.norm(psi_N_hist[-1,:]-check_psi_N[-1,:])
        final_FcN_compare = np.linalg.norm(Fc_N_hist[-1,:] + force_on_1_N[-1,:])
        final_L_B1_compare = np.linalg.norm(L_B1_hist[-1,:]-check_LB1[-1,:])
        final_L_B2_compare = np.linalg.norm(L_B2_hist[-1,:]-check_LB2[-1,:])

        num_coeffs = np.array([np.power(wc * h, 2), 2 * np.power(wc * h, 2), np.power(wc * h, 2)])
        denom_coeffs = np.array([-4 + 4 * k * h - np.power(wc * h, 2),8 - 2 * np.power(wc * h, 2),4 + 4 * k * h + np.power(wc * h, 2)])

        # Calculations
        a = denom_coeffs[1] / denom_coeffs[2]
        b = denom_coeffs[0] / denom_coeffs[2]
        c = num_coeffs[2] / denom_coeffs[2]
        d = num_coeffs[1] / denom_coeffs[2]
        e = num_coeffs[0] / denom_coeffs[2]

        check_filtered_FcN[0:2] = F_filtered_hist[0:2]
        check_filtered_LB1[0:2] = T1_filtered_hist[0:2]
        check_filtered_LB2[0:2] = T2_filtered_hist[0:2]

        for i in range(2,r_B1N_N_hist.shape[0]):
            check_filtered_FcN[i] = a*check_filtered_FcN[i-1]+b*check_filtered_FcN[i-2]+c*np.linalg.norm(Fc_N_hist[i,:])+d*np.linalg.norm(Fc_N_hist[i-1,:])+e*np.linalg.norm(Fc_N_hist[i-2,:])
            check_filtered_LB1[i] = a*check_filtered_LB1[i-1]+b*check_filtered_LB1[i-2]+c*np.linalg.norm(L_B1_hist[i,:])+d*np.linalg.norm(L_B1_hist[i-1,:])+e*np.linalg.norm(L_B1_hist[i-2,:])
            check_filtered_LB2[i] = a*check_filtered_LB2[i-1]+b*check_filtered_LB2[i-2]+c*np.linalg.norm(L_B2_hist[i,:])+d*np.linalg.norm(L_B2_hist[i-1,:])+e*np.linalg.norm(L_B2_hist[i-2,:])

        final_filtered_FcN_compare = F_filtered_hist[-1]-check_filtered_FcN[-1]
        final_filtered_LB1_compare = T1_filtered_hist[-1]-check_filtered_LB1[-1]
        final_filtered_LB2_compare = T2_filtered_hist[-1]-check_filtered_LB2[-1]

    # Plotting
    plt.close("all")
    plt.figure()
    plt.clf()
    for i in range(3):
        plt.semilogy(constraintTimeData, np.abs(psi_N_hist[:, i]))
    plt.semilogy(constraintTimeData, np.linalg.norm(psi_N_hist,axis=1))
    plt.legend([r'$\psi_1$',r'$\psi_2$',r'$\psi_3$',r'$\psi$ magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'variation from fixed position: $\psi$ (meters)')
    plt.title('Direction Constraint Violation Components')

    plt.figure()
    plt.clf()
    for i in range(3):
        plt.semilogy(constraintTimeData, np.abs(4*np.arctan(sigma_B2B1[:, i]) * macros.R2D))
    plt.semilogy(constraintTimeData, np.linalg.norm(4*np.arctan(sigma_B2B1) * macros.R2D,axis=1))
    plt.legend([r'$\phi_1$',r'$\phi_2$',r'$\phi_3$',r'$\phi$ magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'relative attitude angle: $\phi$ (deg)')
    plt.title('Attitude Constraint Violation Components')

    plt.figure()
    plt.clf()
    for i in range(3):
        plt.semilogy(constraintTimeData, np.abs(Fc_N_hist[:, i]))
    plt.semilogy(constraintTimeData, np.linalg.norm(Fc_N_hist,axis=1))
    plt.legend([r'$FcN_1$',r'$FcN_2$',r'$FcN_3$',r'$FcN$ magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'Constraint force: $FcN$ (N)')
    plt.title('Constraint Force')

    plt.figure()
    plt.clf()
    plt.semilogy(constraintTimeData, F_filtered_hist)
    plt.semilogy(constraintTimeData, np.linalg.norm(Fc_N_hist,axis=1))
    plt.legend([r'F_filtered magnitude',r'F_unfiltered magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'Force(N)')
    plt.title('Comparison between Filtered and Unifiltered Constraint Force')

    plt.figure()
    plt.clf()
    plt.semilogy(constraintTimeData, T2_filtered_hist)
    plt.semilogy(constraintTimeData, np.linalg.norm(L_B2_hist,axis=1))
    plt.legend([r'T1_filtered magnitude',r'T1_unfiltered magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'Torque(N.m)')
    plt.title('Comparison between Filtered and Unifiltered Constraint Torque on s/c 2')

    plt.figure()
    plt.clf()
    plt.semilogy(constraintTimeData, T1_filtered_hist)
    plt.semilogy(constraintTimeData, np.linalg.norm(L_B1_hist,axis=1))
    plt.legend([r'T2_filtered magnitude',r'T2_unfiltered magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'Torque(N.m)')
    plt.title('Comparison between Filtered and Unifiltered Constraint Torque on s/c 1')

    plt.figure()
    plt.clf()
    for i in range(3):
        plt.semilogy(constraintTimeData, np.abs(psi_N_hist[:, i]))
    plt.semilogy(constraintTimeData, np.linalg.norm(psi_N_hist,axis=1))
    plt.legend([r'$\psi_1$',r'$\psi_2$',r'$\psi_3$',r'$\psi$ magnitude'])
    plt.xlabel('time (seconds)')
    plt.ylabel(r'variation from fixed position: $\psi$ (meters)')
    plt.title('Direction Constraint Violation Components in Inertial frame')

    if show_plots:
        plt.show()
    plt.close("all")

    accuracy = 1E-08
    np.testing.assert_allclose(final_psi_compare,0,atol = accuracy, err_msg = 'direction constraint output message norm is incorrect')
    np.testing.assert_allclose(final_FcN_compare,0,atol = accuracy, err_msg = 'constraint force output message norm is incorrect')
    np.testing.assert_allclose(final_L_B1_compare,0,atol = accuracy, err_msg = 'constraint torque on s/c 1 output message norm is incorrect')
    np.testing.assert_allclose(final_L_B2_compare,0,atol = accuracy, err_msg = 'constraint torque on s/c 2 output message norm is incorrect')
    np.testing.assert_allclose(final_filtered_FcN_compare,0,atol = accuracy, err_msg = 'filtered constraint force output message norm is incorrect')
    np.testing.assert_allclose(final_filtered_LB1_compare,0,atol = accuracy, err_msg = 'filtered constraint torque on s/c 1 output message norm is incorrect')
    np.testing.assert_allclose(final_filtered_LB2_compare,0,atol = accuracy, err_msg = 'filtered constraint torque on s/c 2 output message norm is incorrect')

    if useConstEffector == 0:
        assert np.linalg.norm(Fc_N_hist[-1,:])==0,"deviceStatus 0 test case failed"
    elif useConstEffector == -1:
        assert np.linalg.norm(Fc_N_hist[-1,:])>0,"deviceStatus -1 test case failed"
    else:
        assert np.linalg.norm(Fc_N_hist[-1,:])>0,"deviceStatus 1 test case failed"



    if wc == 0.1 and useConstEffector == 1:
        assert F_filtered_hist[-1]>0,"positive cut off frequency test case failed"
    elif wc == 0 and useConstEffector == 1:
        assert F_filtered_hist[-1]==0,"zero cut off frequency test case failed"
    elif wc == -1 and useConstEffector == 1:
        assert F_filtered_hist[-1]==0,"negative cut off frequency test case failed"

def test_constraintEffectorDeviceStatusGatesLoads():
    r"""Module Unit Test
    **Validation Test Description**

    This unit test checks that the device status message gates the constraint loads themselves and not only the module
    output message. The two spacecraft of ``test_constraintEffectorAllCases`` start in a state that already satisfies
    the constraint, so the constraint force there is negligible and the recorded dynamics cannot distinguish an
    enabled effector from a disabled one. This test therefore uses a different premise: both spacecraft start at rest
    with their attachment points held apart by more than the constraint length, so an enabled constraint imparts a
    large impulse.

    **Description of the test**

    The scenario runs four times: with the device status commanding the effector off, commanding it on, commanding
    it on before switching it off halfway through the run, and commanding it off before switching it on halfway
    through the run. Each run initializes the effector's cached status to match the initial command. The accumulated
    center of mass delta-V of both spacecraft is recorded, along with the constraint force and torques in the output
    message and the total linear momentum of the two spacecraft. Because the constraint effector is the only effector
    attached to either spacecraft, the disabled run must accumulate no delta-V, and every run must keep the zero
    initial momentum. The enabled run must accumulate a delta-V far above that tolerance, which confirms the
    configuration exercises the constraint. The run that switches off must end with zero force and torque in its
    output message and accumulate no further delta-V, which confirms that the stored loads are cleared along with the
    applied ones, while still reporting the direction constraint violation that the logged spacecraft states imply,
    since that violation is a measurement of the drift rather than a load. The run that switches on must accumulate a
    measurable delta-V while keeping zero momentum, which confirms that a constraint disabled through initialization
    still assigns each spacecraft its own load once enabled.
    """
    accuracy = 1E-08
    momentumAccuracy = 1E-06  # [kg m/s]
    psiAccuracy = 1E-05  # [m] bounds the drift between the reported violation and the logged states
    off = run_deviceStatus_case(0)
    on = run_deviceStatus_case(1)
    onOff = run_deviceStatus_case(1, switchTime=0.5)  # [s]
    offOn = run_deviceStatus_case(0, switchTime=0.5)  # [s]

    for runName, run in (("off", off), ("on", on), ("on then off", onOff), ("off then on", offOn)):
        assert run.momentum < momentumAccuracy, (
            f"{runName} run changed the total linear momentum by {run.momentum:.3e} kg m/s")
    assert on.dvMax > 1E-03, "enabled constraint imparted no measurable impulse, so this test case is not discriminating"
    assert offOn.dvMax > 1E-03, "constraint enabled after a disabled initialization imparted no measurable impulse"
    assert on.dvAfterSwitch > 1E-03, "enabled constraint imparted no impulse over the second half of the run, so the switched off run is not discriminating"
    assert np.linalg.norm(onOff.psiExpected_N) > 5 * psiAccuracy, "released spacecraft barely drifted apart, so the reported violation is not discriminating"
    np.testing.assert_allclose(off.dvMax,0,atol = accuracy, err_msg = 'disabled constraint still accelerated the spacecraft')
    np.testing.assert_allclose(onOff.finalLoads,0,atol = accuracy, err_msg = 'constraint switched off still reported loads in its output message')
    np.testing.assert_allclose(onOff.dvAfterSwitch,0,atol = accuracy, err_msg = 'constraint switched off kept accelerating the spacecraft')
    np.testing.assert_allclose(onOff.psi_N,onOff.psiExpected_N,atol = psiAccuracy, err_msg = 'constraint switched off stopped reporting the direction constraint violation')


DeviceStatusRun = namedtuple("DeviceStatusRun", "dvMax dvAfterSwitch finalLoads psi_N psiExpected_N momentum")


def run_deviceStatus_case(initialStatus, switchTime=None):
    """Run the stretched-constraint case, toggling the device status at ``switchTime`` [s] when given.

    Returns the peak center of mass delta-V over the run and the peak accumulated after the switch [m/s], the
    final constraint force and torques, the reported and
    state-derived direction constraint violations [m], and the peak magnitude of the total linear momentum of the
    two spacecraft [kg m/s].
    """
    unitTestSim = SimulationBaseClass.SimBaseClass()

    unitTaskName = "unitTask"
    unitProcessName = "TestProcess"
    testProcessRate = macros.sec2nano(0.001)  # [ns]
    testProc = unitTestSim.CreateNewProcess(unitProcessName)
    testProc.addTask(unitTestSim.CreateNewTask(unitTaskName, testProcessRate))

    scObject1 = spacecraft.Spacecraft()
    scObject1.ModelTag = "spacecraftBody1"
    scObject2 = spacecraft.Spacecraft()
    scObject2.ModelTag = "spacecraftBody2"

    integratorObject1 = svIntegrators.svIntegratorRKF45(scObject1)
    scObject1.setIntegrator(integratorObject1)
    scObject1.syncDynamicsIntegration(scObject2)

    for scObject in (scObject1, scObject2):
        scObject.hub.mHub = 750.0  # [kg]
        scObject.hub.r_BcB_B = [[0.0], [0.0], [1.0]]  # [m]
        scObject.hub.IHubPntBc_B = [[600.0, 0.0, 0.0], [0.0, 600.0, 0.0], [0.0, 0.0, 600.0]]  # [kg m^2]

    # both hubs start at rest, with the attachment points stretched past the constraint length
    linkAxis = np.array([1.0, 0.0, 0.0])
    COMoffset = 0.1     # [m] hub COM to attachment point, same for both spacecraft
    l = 0.1             # [m] constraint length
    stretch = 1E-03     # [m] initial constraint violation
    r_P1B1_B1 = linkAxis * COMoffset
    r_P2B2_B2 = -linkAxis * COMoffset
    r_P2P1_B1Init = linkAxis * l
    scObject1.hub.r_CN_NInit = np.zeros(3)
    scObject2.hub.r_CN_NInit = r_P1B1_B1 + r_P2P1_B1Init - r_P2B2_B2 + linkAxis * stretch

    constraintEffector = constraintDynamicEffector.ConstraintDynamicEffector()
    constraintEffector.ModelTag = "constraintEffector"
    constraintEffector.setR_P1B1_B1(r_P1B1_B1)
    constraintEffector.setR_P2B2_B2(r_P2B2_B2)
    constraintEffector.setR_P2P1_B1Init(r_P2P1_B1Init)
    constraintEffector.setAlpha(1E3)  # [-]
    constraintEffector.setBeta(1E3)  # [-]
    constraintEffector.setFilter_Data(0.1,1.0,0.7)
    constraintEffector.effectorStatus = initialStatus

    effectorStatusMsgPayload = messaging.DeviceStatusMsgPayload()
    effectorStatusMsgPayload.deviceStatus = initialStatus
    effectorStatusMsg = messaging.DeviceStatusMsg().write(effectorStatusMsgPayload)
    constraintEffector.effectorStatusInMsg.subscribeTo(effectorStatusMsg)

    scObject1.addDynamicEffector(constraintEffector)
    scObject2.addDynamicEffector(constraintEffector)

    datLog1 = scObject1.scStateOutMsg.recorder()
    datLog2 = scObject2.scStateOutMsg.recorder()
    cnstLog = constraintEffector.constraintElements.recorder()
    unitTestSim.AddModelToTask(unitTaskName, scObject1)
    unitTestSim.AddModelToTask(unitTaskName, scObject2)
    unitTestSim.AddModelToTask(unitTaskName, constraintEffector)
    unitTestSim.AddModelToTask(unitTaskName, datLog1)
    unitTestSim.AddModelToTask(unitTaskName, datLog2)
    unitTestSim.AddModelToTask(unitTaskName, cnstLog)

    finalTime = 1.0  # [s]
    unitTestSim.InitializeSimulation()
    if switchTime is not None:
        unitTestSim.ConfigureStopTime(macros.sec2nano(switchTime))
        unitTestSim.ExecuteSimulation()
        effectorStatusMsgPayload.deviceStatus = 1 - initialStatus
        effectorStatusMsg.write(effectorStatusMsgPayload, unitTestSim.TotalSim.CurrentNanos)
    unitTestSim.ConfigureStopTime(macros.sec2nano(finalTime))
    unitTestSim.ExecuteSimulation()

    # the effector reads the switched status on its next task step, so skip two steps before measuring the growth
    splitTime = switchTime if switchTime is not None else finalTime / 2  # [s]
    split = np.searchsorted(datLog1.times(), macros.sec2nano(splitTime) + 2 * testProcessRate)
    dvAfterSwitch = max(np.max(np.abs(datLog1.TotalAccumDV_CN_N[split:] - datLog1.TotalAccumDV_CN_N[split])),
                        np.max(np.abs(datLog2.TotalAccumDV_CN_N[split:] - datLog2.TotalAccumDV_CN_N[split])))
    dvMax = max(np.max(np.abs(datLog1.TotalAccumDV_CN_N)), np.max(np.abs(datLog2.TotalAccumDV_CN_N)))
    finalLoads = np.concatenate((cnstLog.Fc_N[-1], cnstLog.L1_B1[-1], cnstLog.L2_B2[-1]))
    dcm_B1N = RigidBodyKinematics.MRP2C(datLog1.sigma_BN[-1])
    dcm_B2N = RigidBodyKinematics.MRP2C(datLog2.sigma_BN[-1])
    psiExpected_N = (datLog2.r_BN_N[-1] + dcm_B2N.T @ r_P2B2_B2 - datLog1.r_BN_N[-1] - dcm_B1N.T @ r_P1B1_B1
                     - dcm_B1N.T @ r_P2P1_B1Init)
    momentum_N = scObject1.hub.mHub * datLog1.v_CN_N + scObject2.hub.mHub * datLog2.v_CN_N  # [kg m/s]
    return DeviceStatusRun(dvMax, dvAfterSwitch, finalLoads, cnstLog.psi_N[-1], psiExpected_N,
                           np.max(np.linalg.norm(momentum_N, axis=1)))


@pytest.mark.parametrize("integrator_name", ["svIntegratorRKF45", "svStochasticIntegratorSOSRI"])
@pytest.mark.parametrize("hub_first", [True, False])
def test_constraint_on_same_hub_and_rotated_branch(integrator_name, hub_first):
    """Check restoring loads in either endpoint order and preserve the accepted output between updates."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    step = macros.sec2nano(0.1)  # [ns]
    process.addTask(sim.CreateNewTask("task", step))
    sc = spacecraft.Spacecraft()
    sc.setIntegrator(getattr(svIntegrators, integrator_name)(sc))
    sc.hub.mHub = 10.0  # [kg]
    sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
    spin = spinningBodyOneDOFStateEffector.SpinningBodyOneDOFStateEffector()
    spin.mass = 1.0  # [kg]
    spin.sHat_S = [1.0, 0.0, 0.0]  # [-]
    spin.dcm_S0B = np.eye(3).tolist()
    spin.IPntSc_S = np.eye(3).tolist()  # [kg*m^2]
    spin.r_SB_B = [0.0, 2.0, 0.0]  # [m]
    spin.thetaInit = np.pi / 2  # [rad]
    sc.addStateEffector(spin)
    constraint = constraintDynamicEffector.ConstraintDynamicEffector()
    constraint.setK_d(10.0)  # [N/m]
    constraint.setK_a(1.0)  # [N*m]
    constraint.setFilter_Data(1.0, step * macros.NANO2SEC, 0.7)  # [rad/s], [s], [1/s]
    if hub_first:
        constraint.setR_P1B1_B1(spin.r_SB_B)
        sc.addDynamicEffector(constraint)
        spin.addDynamicEffector(constraint)
    else:
        constraint.setR_P2B2_B2(spin.r_SB_B)
        spin.addDynamicEffector(constraint)
        sc.addDynamicEffector(constraint)
    reader = constraint.constraintElements.addSubscriber()
    joint = spin.spinningBodyOutMsg.addSubscriber()
    sim.AddModelToTask("task", sc)
    sim.AddModelToTask("task", constraint)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(0)
    sim.ExecuteSimulation()
    np.testing.assert_allclose(reader().psi_N, 0.0, atol=1e-14)  # [m]
    np.testing.assert_allclose(reader().Fc_N, 0.0, atol=1e-13)  # [N]
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()
    assert 0.0 < joint().theta < spin.thetaInit
    assert joint().thetaDot < 0.0
    torque = constraint.getK_a() * np.tan(joint().theta / 4)  # [N*m]
    first_torque = np.array([torque if hub_first else -torque, 0.0, 0.0])  # [N*m]
    np.testing.assert_allclose(reader().L1_B1, first_torque, rtol=1e-12, atol=1e-13)
    np.testing.assert_allclose(reader().L2_B2, -first_torque, rtol=1e-12, atol=1e-13)
    filtered_torque = reader().L1_mag_filtered  # [N*m]
    assert filtered_torque > 0.0
    status = messaging.DeviceStatusMsgPayload()
    status.deviceStatus = 0
    command = messaging.DeviceStatusMsg().write(status, step + step // 2)
    constraint.effectorStatusInMsg.subscribeTo(command)
    fields = ("Fc_N", "L1_B1", "L2_B2", "psi_N", "Fc_mag_filtered", "L1_mag_filtered", "L2_mag_filtered")
    sample = {field: np.array(getattr(reader(), field)) for field in fields}
    constraint.UpdateState(step + step // 2)
    constraint.writeOutputStateMessage(step + step // 2)
    assert reader.timeWritten() == step
    for field, expected in sample.items():
        np.testing.assert_array_equal(getattr(reader(), field), expected)
    sim.ConfigureStopTime(2 * step)
    sim.ExecuteSimulation()
    assert reader.timeWritten() == 2 * step
    np.testing.assert_array_equal(reader().L1_B1, np.zeros(3))
    np.testing.assert_array_equal(reader().L2_B2, np.zeros(3))

    # The first publication for a new epoch can also occur after the next command arrives.
    sc.UpdateState(3 * step)
    status.deviceStatus = 1
    command.write(status, 3 * step + step // 2)
    constraint.UpdateState(3 * step + step // 2)
    assert reader.timeWritten() == 3 * step
    np.testing.assert_array_equal(reader().L1_B1, np.zeros(3))
    sc.UpdateState(4 * step)
    constraint.UpdateState(4 * step)
    assert np.linalg.norm(reader().L1_B1) > 0.0


def test_same_tick_replaces_filtered_constraint_loads():
    """A revised force and both torques occupy one sample of the filter history."""
    primary, secondary = spacecraft.Spacecraft(), spacecraft.Spacecraft()
    primary.syncDynamicsIntegration(secondary)
    constraint = constraintDynamicEffector.ConstraintDynamicEffector()
    constraint.setK_d(1.0)  # [N/m]
    constraint.setR_P1B1_B1([0.0, 2.0, 0.0])  # [m]
    constraint.setR_P2B2_B2([0.0, 3.0, 0.0])  # [m]
    constraint.setR_P2P1_B1Init([0.0, 1.0, 0.0])  # [m]
    constraint.setFilter_Data(1.0, 1.0, 0.5)  # [rad/s], [s], [1/s]
    ref = messaging.TransRefMsgPayload()
    source = messaging.TransRefMsg().write(ref)
    secondary.transRefInMsg.subscribeTo(source)
    for sc in (primary, secondary):
        sc.hub.mHub = 10.0  # [kg]
        sc.hub.IHubPntBc_B = np.eye(3).tolist()  # [kg*m^2]
        sc.addDynamicEffector(constraint)
    reader = constraint.constraintElements.addSubscriber()
    primary.Reset(0)
    secondary.Reset(0)
    constraint.Reset(0)

    def filtered(sample):
        return np.array([sample.Fc_mag_filtered, sample.L1_mag_filtered, sample.L2_mag_filtered])

    for gap, publish in [(1.0, constraint.UpdateState), (2.0, constraint.UpdateState),
                         (3.0, constraint.writeOutputStateMessage)]:  # [m]
        ref.r_RN_N = [gap, 0.0, 0.0]
        source.write(ref, 0)
        primary.UpdateState(0)
        publish(0)
        initial = gap * np.array([1.0, 2.0, 3.0])  # [N], [N*m], [N*m] from the lever arms
        np.testing.assert_allclose(filtered(reader()), initial / 7)

    # The configured filter has numerator [1, 2, 1] and denominator [7, -6, 3].
    inputs = [np.zeros(3), initial]
    outputs = [np.zeros(3), initial / 7]
    for seconds in (1, 2):
        tick = macros.sec2nano(seconds)  # [ns]
        primary.UpdateState(tick)
        constraint.UpdateState(tick)
        if seconds == 1:
            ref.r_RN_N = [4.0, 0.0, 0.0]  # [m] replace a sample with nonzero filter history
            source.write(ref, tick)
            primary.UpdateState(tick)
            constraint.UpdateState(tick)
        sample = reader()
        magnitudes = np.linalg.norm([sample.Fc_N, sample.L1_B1, sample.L2_B2], axis=1)
        expected = (magnitudes + 2 * inputs[-1] + inputs[-2] + 6 * outputs[-1] - 3 * outputs[-2]) / 7
        np.testing.assert_allclose(filtered(sample), expected)
        inputs.append(magnitudes)
        outputs.append(expected)


if __name__ == "__main__":
    test_constraintEffectorAllCases(True,0.1,-1)
