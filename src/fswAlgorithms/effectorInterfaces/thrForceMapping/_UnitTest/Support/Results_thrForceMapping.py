''' '''
import numpy as np


class Results_thrForceMapping():
    def __init__(self, Lr, COrig, COM, rData, gData, thrForceSign, thrForceMag, angErrThresh, numThrusters, epsilon, use2ndLoop):
        self.rData = np.array(rData)
        self.gData = np.array(gData)
        self.Lr_B = np.array(Lr) #Original Requested Torque in B Frame
        self.COM = COM

        self.thrForceSign = thrForceSign # -1 is DV thrusters; +1 is RCS thrusters
        self.thrForceMag = thrForceMag # specifies the max thrust for each thruster
        self.angErrThresh = angErrThresh # Determines when the thrusters are considered saturated

        self.numThrusters = numThrusters # number of explicitly configured thrusters

        self.C = np.array(COrig) # Control "Frame" (could be 1, 2, or 3 axii controllable)
        self.C = np.reshape(self.C, ((len(self.C)//3), 3), order='C')

        self.epsilon = epsilon
        self.use2ndLoop = use2ndLoop
        return

    def results_thrForceMapping(self):
        # Produce the forces with all thrusters included
        Lr_offset = [0.0, 0.0, 0.0]
        CT = np.transpose(self.C)

        # Compute D Matrix and Determine Force
        D = np.zeros((3,len(self.rData)))
        for i in range(len(self.rData)):
            D[:,i] = np.cross((self.rData[i,:] - self.COM), self.gData[i,:])
            if(self.thrForceSign < 0):
                Lr_offset -= self.thrForceMag[i]*D[:,i]

        self.Lr_B = self.Lr_B + Lr_offset
        Lr_Bar = np.dot(self.C, self.Lr_B)
        DNew = D
        if self.thrForceSign > 0:
            F = np.zeros(D.shape[1])
            first = self.onPulsingForces(D[:, :self.numThrusters], Lr_Bar)
            if first is not None:
                F[:self.numThrusters] = first
                if self.use2ndLoop and np.any(first > 0.0):
                    selected = np.flatnonzero(first > 0.0)
                    DNew = D[:, selected]
                    second = self.onPulsingForces(DNew, Lr_Bar)
                    if second is not None:
                        limits = np.asarray(self.thrForceMag[:self.numThrusters])
                        limits = limits * (1.0 + 64.0 * np.finfo(float).eps)  # [N]
                        if np.any(first > limits) or np.all(second <= limits[selected]):
                            F[selected] = second
        else:
            F = self.mapToForce(D, Lr_Bar)
            selected = -F > self.epsilon
            DNew = D[:, selected]
            F[:] = 0.0  # [N]
            F[selected] = self.mapToForce(DNew, Lr_Bar)

        # Clamp numerical sign noise before deciding whether the off-pulsing allocation needs repair.
        if self.thrForceSign < 0:
            force_tolerance = 64.0 * np.finfo(float).eps * np.max(np.abs(F))  # [N]
            F[(F > 0.0) & (F <= force_tolerance)] = 0.0  # [N]
        if self.thrForceSign < 0 and np.any(F > 0.0):
            # This validation helper is embedded in the module bindings; defer its optimizer import until needed.
            from scipy.optimize import minimize, nnls

            negative_map = -(self.C @ D[:, :self.numThrusters])  # [m]
            map_scale = np.max(np.linalg.norm(negative_map, axis=0))  # [m]
            target_norm = np.linalg.norm(Lr_Bar)  # [N*m]
            F = np.zeros_like(F)
            if target_norm > 0.0 and map_scale > 0.0:
                normalized_map = negative_map / map_scale
                coefficients, _ = nnls(normalized_map, Lr_Bar / target_norm)
                # Remove redundant equality rows using SVD, independently of the C implementation's QR.
                left, singular_values, _ = np.linalg.svd(normalized_map, full_matrices=False)
                rank = np.count_nonzero(singular_values > 64.0 * np.finfo(float).eps * singular_values[0])
                constraints = left[:, :rank].T @ normalized_map
                achieved = constraints @ coefficients
                solution = minimize(lambda x: 0.5 * np.dot(x, x), coefficients, jac=lambda x: x,
                                    constraints={"type": "eq", "fun": lambda x: constraints @ x - achieved,
                                                 "jac": lambda x: constraints},
                                    bounds=[(0.0, None)] * self.numThrusters, method="SLSQP",
                                    options={"ftol": 1e-12, "maxiter": 200})
                if not solution.success:
                    raise RuntimeError("Independent minimum-force allocation failed: " + solution.message)
                F[:self.numThrusters] = -solution.x * target_norm / map_scale

        # compare the reduced torque [C]^T [C] Lr in body frame components with [D] F
        Lr_Bar_B = np.dot(CT, Lr_Bar)
        angle = self.results_computeAngErr(D, Lr_Bar_B, F)

        if angle > self.angErrThresh:

            maxFractUse = 0.0
            for i in range(0, self.numThrusters):
                if self.thrForceMag[i] > 0 and abs(F[i])/self.thrForceMag[i] > maxFractUse:
                    maxFractUse = abs(F[i])/self.thrForceMag[i]
            if maxFractUse > 1.0:
                F = F/maxFractUse
                angleErr = self.results_computeAngErr(D, Lr_Bar_B, F)

        return F, DNew

    def results_computeAngErr(self, D, BLr_B, F):
        returnAngle = 0.0
        DT = np.transpose(D)

        if np.linalg.norm(BLr_B) > 10 ** -9:
            tauActual_B = [0.0, 0.0, 0.0]
            BLr_B_hat = BLr_B / np.linalg.norm(BLr_B)
            for i in range(0, self.numThrusters):
                if abs(F[i]) < self.thrForceMag[i]:
                    thrForce = F[i]
                else:
                    thrForce = self.thrForceMag[i] * abs(F[i]) / F[i]

                LrEffector_B = thrForce * DT[i, :]
                tauActual_B += LrEffector_B

            magnitude = np.linalg.norm(tauActual_B)
            if magnitude == 0.0:
                return np.pi / 2.0  # [rad] zero thrust for an unsupported request
            tauActual_B = tauActual_B / magnitude

            if np.dot(BLr_B_hat, tauActual_B) < 1.0:
                returnAngle = np.arccos(np.dot(BLr_B_hat, tauActual_B))

        return returnAngle

    def numRelEqualElements(self, array1, array2, accuracy):
        count = 0
        for i in range(3):
            if abs(array1[i] - array2[i]) < accuracy:
                count += 1
        return count

    def mapToForce(self, D, Lr_Bar):
        numControlAxes = 0
        for i in range(0, len(self.C)):
            if not np.array_equal(self.C[i, :], [0.0, 0.0, 0.0]):
                numControlAxes = numControlAxes + 1
        numThr = 0
        for i in range(0, len(D[0])):
            if not np.array_equal(D[:, i], [0.0, 0.0, 0.0]):
                numThr = numThr + 1
        D = np.matmul(self.C, D)
        DT = np.transpose(D)
        DDT = np.eye(3)
        for i in range(0, numControlAxes):
            for j in range(0, numControlAxes):
                DDT[i][j] = 0.0
                for k in range(0, numThr):
                    DDT[i][j] += D[i][k] * D[j][k]
        try:
            DDTInv = np.linalg.inv(DDT)
            if np.linalg.det(DDT) < self.epsilon:
                raise np.linalg.LinAlgError()
        except:
            DDTInv = np.zeros((3, 3))
            print("Singular Matrix! Outputting Zeros.")

        DDTInvLr_Bar = np.dot(DDTInv, Lr_Bar)
        F = np.dot(DT, DDTInvLr_Bar)
        return F

    def subtractPairwiseNullSpace(self, F, D):

        for i in range(self.numThrusters):
            if F[i] < 0.0:
                for j in range(self.numThrusters):
                    if (np.allclose(D[:, i], D[:, j], atol=self.epsilon) and i != j):
                        F[j] -= F[i]
                        break
                F[i] = 0.0

        return F

    def onPulsingForces(self, D, target):
        """Use an orthonormal null-space basis to check an on-pulsing allocation.

        :param D: active body torque map [m]
        :param target: torque request in control axes [N*m]
        :return: forces [N] or ``None`` if the allocation cannot be used
        """
        controlled = np.any(self.C != 0.0, axis=1)
        mapping = self.C[controlled] @ D
        if np.linalg.det(mapping @ mapping.T) <= self.epsilon:
            return None
        forces = np.linalg.lstsq(mapping, target[controlled], rcond=None)[0]
        tolerance = 64.0 * np.finfo(float).eps * np.max(np.abs(forces))  # [N]
        negative = forces < -tolerance
        if np.any(negative):
            _, _, vh = np.linalg.svd(mapping, full_matrices=True)
            basis = vh[mapping.shape[0]:]
            direction = basis.T @ basis.sum(axis=1)
            if np.any(direction[negative] <= np.sqrt(np.finfo(float).eps)):
                return None
            forces += np.max(-forces[negative] / direction[negative]) * direction
        if np.any(negative) or np.any(forces < 0.0):
            forces[np.abs(forces) <= tolerance] = 0.0  # [N]
        if np.any(forces < 0.0):
            return None
        return forces

    def subtractMin(self, F, size):
        minValue = 0.0
        for i in range(size):
            if F[i] < minValue:
                minValue = F[i]

        for i in range(size):
            F[i] -= minValue

        return F
