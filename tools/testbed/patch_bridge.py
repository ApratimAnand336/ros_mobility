#!/usr/bin/env python3
"""Patch the TEST BED's copy of MobilityBridge.cs (never ~/ROS_unity's original) so the
steering can have its own motor and a self-locking worm, like the real rover
(docs/DYNAMIC_PID.md section 11):

  steerKt / steerKe / steerResistance (< 0 = use the shared kt / ke / resistance)
  steerSelfLocking: once |u| < steerLockDuty the steering joint is held where it is
  (until |u| > steerReleaseDuty)
      (a stiff position drive): the ground cannot turn it, only the motor (the worm locks)

Every replacement must match exactly once, so a changed upstream file fails loudly here
instead of producing a silently different bridge.
  python3 patch_bridge.py <path/to/MobilityBridge.cs>
"""
import sys

p = sys.argv[1]
s = open(p).read()
if "steerSelfLocking" in s:
    print("already patched")
    sys.exit(0)


def rep(a, b):
    global s
    n = s.count(a)
    if n != 1:
        sys.exit(f"patch_bridge: expected 1 match, found {n}: {a[:70]!r}")
    s = s.replace(a, b)


rep("""    public float steerMaxTorque = 150f;     // N m, joint side
""", """    public float steerMaxTorque = 150f;     // N m, joint side
    [Header("TEST BED patch (ros_mobility tools/testbed): own steering motor + worm lock")]
    public float steerKt = -1f;             // N m / A (incl. gear efficiency); < 0 = kt
    public float steerKe = -1f;             // V s / rad; < 0 = ke
    public float steerResistance = -1f;     // ohm; < 0 = resistance
    public bool steerSelfLocking = false;
    public float steerLockDuty = 0.02f;     // |u| below this: the worm holds the joint
    public float steerReleaseDuty = 0.05f;  // ... and lets go only above this (friction
                                            // hysteresis: a worm needs a push to start)
    public float steerLockStiffness = 20000f;   // N m / rad
    public float steerLockDamping = 400f;       // N m s / rad
    bool[] steerLocked = new bool[4];
""")
rep("""                SetMotorDrive(rc.SteerJoint(i), BemfDamping(steerGearRatio), steerMaxTorque);""",
    """                SetMotorDrive(rc.SteerJoint(i), SteerBemfDamping(), steerMaxTorque);
                steerLocked[i] = false;""")
rep("""    float BemfDamping(float gear) => gear * gear * kt * ke / Mathf.Max(1e-6f, resistance);""",
    """    float BemfDamping(float gear) => gear * gear * kt * ke / Mathf.Max(1e-6f, resistance);
    float SKt => steerKt > 0f ? steerKt : kt;
    float SKe => steerKe > 0f ? steerKe : ke;
    float SR => steerResistance > 0f ? steerResistance : resistance;
    float SteerBemfDamping() => steerGearRatio * steerGearRatio * SKt * SKe / Mathf.Max(1e-6f, SR);
    float SteerStallTorque() => steerGearRatio * SKt * busVoltage / Mathf.Max(1e-6f, SR);

    /// Worm lock (test bed): hold the joint with a stiff drive at the angle where the motor
    /// let go; release to the plain back-EMF damping drive when the motor pushes again.
    void SteerLock(int i, ArticulationBody s, bool lockIt)
    {
        if (lockIt == steerLocked[i]) return;
        steerLocked[i] = lockIt;
        ArticulationDrive d = s.xDrive;
        d.target = s.jointPosition[0] * Mathf.Rad2Deg;
        d.targetVelocity = 0f;
        if (lockIt) { d.stiffness = steerLockStiffness * Mathf.Deg2Rad; d.damping = steerLockDamping; d.forceLimit = 1e6f; }
        else { d.stiffness = 0f; d.damping = SteerBemfDamping(); d.forceLimit = steerMaxTorque; }
        s.xDrive = d;
    }""")
rep("""        float stallS = StallTorque(steerGearRatio), stallD = StallTorque(driveGearRatio);""",
    """        float stallS = SteerStallTorque(), stallD = StallTorque(driveGearRatio);""")
rep("""            var s = rc.SteerJoint(i);
            float tauS = Mathf.Clamp(u[i] * stallS, -steerMaxTorque, steerMaxTorque) * rc.SteerSign(i);
            if (modelSteerFriction) tauS += SteerFriction(s.jointVelocity[0]);
            s.jointForce = new ArticulationReducedSpace(tauS);""",
    """            var s = rc.SteerJoint(i);
            bool lockIt = steerSelfLocking && Mathf.Abs(u[i]) < (steerLocked[i] ? steerReleaseDuty : steerLockDuty);
            SteerLock(i, s, lockIt);
            float tauS = lockIt ? 0f : Mathf.Clamp(u[i] * stallS, -steerMaxTorque, steerMaxTorque) * rc.SteerSign(i);
            if (modelSteerFriction && !lockIt) tauS += SteerFriction(s.jointVelocity[0]);
            s.jointForce = new ArticulationReducedSpace(tauS);""")
open(p, "w").write(s)
print("patched", p)
