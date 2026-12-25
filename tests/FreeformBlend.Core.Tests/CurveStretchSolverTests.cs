using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Stretch;
using Xunit;

namespace FreeformBlend.Core.Tests;

public sealed class CurveStretchSolverTests
{
    private static BSplineCurveData MakeCubicSingleSpan()
    {
        return new BSplineCurveData
        {
            Degree = 3,
            Knots = BSplineBasis.CreateClampedUniformKnots(3, 1),
            ControlPoints =
            [
                new Vec3(0.0, 0.0, 0.0),
                new Vec3(3.0, 4.0, 0.0),
                new Vec3(7.0, 4.0, 1.0),
                new Vec3(10.0, 0.0, 0.0)
            ]
        };
    }

    private static BSplineCurveData MakeMultiSpanCubicNonUnitDomain()
    {
        var uniform = BSplineBasis.CreateClampedUniformKnots(3, 4);
        var scaled = new double[uniform.Length];
        for (int i = 0; i < uniform.Length; i++)
            scaled[i] = 10.0 + 40.0 * uniform[i]; // domain [10, 50]

        return new BSplineCurveData
        {
            Degree = 3,
            Knots = scaled,
            ControlPoints =
            [
                new Vec3(0.0, 0.0, 0.0),
                new Vec3(2.0, 3.0, 0.5),
                new Vec3(5.0, 4.5, 1.0),
                new Vec3(8.0, 2.0, 0.2),
                new Vec3(11.0, -1.5, -0.4),
                new Vec3(14.0, 1.0, 0.6),
                new Vec3(18.0, 0.0, 0.0)
            ]
        };
    }

    private static BSplineCurveData MakeRationalQuarterCircle(double radius = 10.0)
    {
        double wMid = System.Math.Sqrt(0.5);
        return new BSplineCurveData
        {
            Degree = 2,
            Knots = BSplineBasis.CreateClampedUniformKnots(2, 1),
            ControlPoints =
            [
                new Vec3(radius, 0.0, 0.0),
                new Vec3(radius, radius, 0.0),
                new Vec3(0.0, radius, 0.0)
            ],
            Weights = [1.0, wMid, 1.0]
        };
    }

    [Fact]
    public void InitialState_HasTwoEndHandles_ZeroModification_AndCorrectMaxHandles()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        Assert.Equal(4, prepared.MaxHandles);

        var state = CurveStretchSolver.CreateInitialState(prepared);
        Assert.Equal(2, state.Handles.Count);
        Assert.Equal(0.0, state.Handles[0].Parameter, 12);
        Assert.Equal(1.0, state.Handles[1].Parameter, 12);

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.False(res.WasModified);
        Assert.True(res.MaxCvDisplacement < 1e-12);
        Assert.True(res.MaxCurveDeviation < 1e-12);
    }

    [Fact]
    public void PureRigidTranslation_HasZeroEnergyAndExactShift()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        var shift = new Vec3(4.5, -2.25, 7.0);
        state = CurveStretchSolver.WithHandlePosition(state, 0, state.Handles[0].Position + shift);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + shift);

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.NotNull(res.Curve);
        Assert.True(res.DeformationEnergy < 1e-12);

        for (int i = 0; i < curve.Count; i++)
        {
            Vec3 actualShift = res.Curve!.ControlPoints[i] - curve.ControlPoints[i];
            Assert.True(Vec3.Distance(actualShift, shift) < 1e-10);
        }
    }

    [Fact]
    public void TwoHandleEndpointStretch_ProducesExactProportionalLinearDisplacement()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        var deltaEnd = new Vec3(6.0, -3.0, 2.0);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + deltaEnd);

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.NotNull(res.Curve);
        Assert.True(res.MaxPositionError < 1e-10);

        // For a single-span cubic with uniform knots [0,0,0,0,1,1,1,1], Greville abscissae are 0, 1/3, 2/3, 1.
        double[] greville = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
        for (int i = 0; i < 4; i++)
        {
            Vec3 expectedDelta = deltaEnd * greville[i];
            Vec3 actualDelta = res.Curve!.ControlPoints[i] - curve.ControlPoints[i];
            Assert.True(Vec3.Distance(actualDelta, expectedDelta) < 1e-9,
                $"CV {i} expected delta {expectedDelta}, got {actualDelta}");
        }
    }

    [Fact]
    public void AddAndRemoveHandles_RespectDegreePlusOneLimit_AndZeroJumpOnAdd()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        // Stretch end first, then add handles and verify zero shape jump.
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(2.0, 1.0, 0.0));
        var beforeAdd = CurveStretchSolver.Solve(prepared, state);
        Assert.True(beforeAdd.Success);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, beforeAdd.Curve!, out state));
        Assert.Equal(3, state.Handles.Count);

        var afterAdd = CurveStretchSolver.Solve(prepared, state);
        Assert.True(afterAdd.Success);
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(beforeAdd.Curve!.ControlPoints[i], afterAdd.Curve!.ControlPoints[i]) < 1e-8);

        // Add 4th handle (degree 3 + 1 = 4) -> succeeds; 5th -> rejected.
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, afterAdd.Curve!, out state));
        Assert.Equal(4, state.Handles.Count);
        Assert.False(CurveStretchSolver.TryAddHandle(prepared, state, afterAdd.Curve!, out _));

        // Remove down to 2 -> succeeds; below 2 -> rejected.
        Assert.True(CurveStretchSolver.TryRemoveHandle(state, out state));
        Assert.Equal(3, state.Handles.Count);
        Assert.True(CurveStretchSolver.TryRemoveHandle(state, out state));
        Assert.Equal(2, state.Handles.Count);
        Assert.False(CurveStretchSolver.TryRemoveHandle(state, out _));
    }

    [Fact]
    public void PerHandleTangentLock_PersistsAcrossHandleSwitch_AndMatchesExactDirectionAndScale()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        var initialSolve = CurveStretchSolver.Solve(prepared, state);
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, initialSolve.Curve!, 0, enabled: true);

        // Orient Handle 0 tangent strictly along World X and scale to 1.5x.
        Vec3 oriented = CurveStretchSolver.OrientTangentAlongAxis(state.Handles[0].TangentVector, Vec3.XAxis, flipIfAligned: false);
        state = CurveStretchSolver.WithHandleTangent(state, 0, oriented);
        state = CurveStretchSolver.WithHandleTangentScale(state, 0, 1.5);

        // Switch active handle to Handle 1 and move Handle 1's position; Handle 0 tangent must remain locked.
        state = state with { ActiveHandleIndex = 1 };
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 3.0, 1.0));

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.False(res.IsOverConstrained);
        Assert.True(res.MaxPositionError < 1e-9);
        Assert.True(res.MaxTangentAngleErrorDeg < 1e-6);

        // Verify Handle 0 actual derivative equals target tangent vector (both direction and length).
        Assert.True(Vec3.Distance(res.EvaluatedTangents[0], state.Handles[0].TangentVector) < 1e-8);

        // Repeated click on OrientTangentAlongAxis flips sign cleanly.
        Vec3 flipped = CurveStretchSolver.OrientTangentAlongAxis(state.Handles[0].TangentVector, Vec3.XAxis, flipIfAligned: true);
        Assert.True(Vec3.Dot(flipped, state.Handles[0].TangentVector) < 0.0);
        Assert.Equal(state.Handles[0].TangentVector.Length, flipped.Length, 8);
    }

    [Fact]
    public void FloatingMode_EliminatesDistortionWhenSlidingInteriorHandleAlongOriginalCurve()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared, CurveStretchParameterMode.Locked);
        var baseSolve = CurveStretchSolver.Solve(prepared, state);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, baseSolve.Curve!, out state));
        Assert.Equal(3, state.Handles.Count);

        // Move the middle handle (originally at u=0.5) to the exact point on the original curve at u=0.72.
        prepared.EvaluateOriginal(0.72, out Vec3 pointAt072, out _, out _);
        var lockedState = CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Locked }, 1, pointAt072);
        var floatingState = lockedState with { ParameterMode = CurveStretchParameterMode.Floating };

        var lockedRes = CurveStretchSolver.Solve(prepared, lockedState);
        var floatingRes = CurveStretchSolver.Solve(prepared, floatingState);

        Assert.True(lockedRes.Success);
        Assert.True(floatingRes.Success);

        // Locked forces parameter 0.5 to move to C0(0.72), causing substantial CV displacement and energy.
        Assert.True(lockedRes.MaxCvDisplacement > 0.5);
        Assert.True(lockedRes.DeformationEnergy > 1.0);

        // Floating slides interior handle to u ~= 0.72, yielding near-zero deformation and preserving end locks.
        Assert.InRange(floatingRes.EffectiveParameters[1], 0.715, 0.725);
        Assert.Equal(0.0, floatingRes.EffectiveParameters[0], 12);
        Assert.Equal(1.0, floatingRes.EffectiveParameters[2], 12);
        Assert.True(floatingRes.MaxCvDisplacement < 1e-2);
        Assert.True(floatingRes.DeformationEnergy < lockedRes.DeformationEnergy * 1e-4);
    }

    [Fact]
    public void FloatingMode_OffCurveDrag_HasLowerOrEqualEnergyThanLocked_AndKeepsEndsLocked()
    {
        var curve = MakeMultiSpanCubicNonUnitDomain();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared, CurveStretchParameterMode.Locked);
        var baseSolve = CurveStretchSolver.Solve(prepared, state);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, baseSolve.Curve!, out state));
        var target = state.Handles[1].Position + new Vec3(2.5, 1.8, -0.7);

        var lockedRes = CurveStretchSolver.Solve(
            prepared,
            CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Locked }, 1, target));
        var floatingRes = CurveStretchSolver.Solve(
            prepared,
            CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Floating }, 1, target));

        Assert.True(lockedRes.Success);
        Assert.True(floatingRes.Success);
        Assert.True(floatingRes.MaxPositionError < 1e-8);
        Assert.Equal(0.0, floatingRes.EffectiveParameters[0], 12);
        Assert.Equal(1.0, floatingRes.EffectiveParameters[2], 12);
        Assert.True(floatingRes.DeformationEnergy <= lockedRes.DeformationEnergy + 1e-9);
    }

    [Fact]
    public void RationalNurbsCurve_PreservesWeights_AndSatisfiesExactHandleAndTangentConstraints()
    {
        var arc = MakeRationalQuarterCircle(10.0);
        var prepared = CurveStretchSolver.Prepare(arc);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        var baseSolve = CurveStretchSolver.Solve(prepared, state);
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, baseSolve.Curve!, 0, true);
        state = CurveStretchSolver.WithHandlePosition(state, 1, new Vec3(0.0, 14.0, 2.0));

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.NotNull(res.Curve);
        Assert.True(res.Curve!.IsRational);
        Assert.Equal(arc.Weights!.Length, res.Curve.Weights!.Length);
        for (int i = 0; i < arc.Weights.Length; i++)
            Assert.Equal(arc.Weights[i], res.Curve.Weights[i], 12);

        Assert.True(res.MaxPositionError < 1e-8);
        Assert.True(res.MaxTangentAngleErrorDeg < 1e-5);
    }

    [Fact]
    public void MultiSpanNonUnitDomain_PreservesKnotsAndSatisfiesMultiHandleAndTangent()
    {
        var curve = MakeMultiSpanCubicNonUnitDomain();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);
        var s0 = CurveStretchSolver.Solve(prepared, state);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, s0.Curve!, out state));
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, s0.Curve!, out state));
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, s0.Curve!, 1, true);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 2.0, 1.0));

        Vec3 rotated = CurveStretchSolver.RotateAroundAxis(state.Handles[1].TangentVector, Vec3.ZAxis, System.Math.PI / 12.0);
        state = CurveStretchSolver.WithHandleTangent(state, 1, rotated);

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.False(res.IsOverConstrained);
        Assert.Equal(curve.Knots, res.Curve!.Knots);
        Assert.True(res.MaxPositionError < 1e-8);
        Assert.True(res.MaxTangentAngleErrorDeg < 1e-5);
    }

    [Fact]
    public void DegreeOneLine_StretchesCleanlyWithoutSingularMatrix()
    {
        var line = new BSplineCurveData
        {
            Degree = 1,
            Knots = BSplineBasis.CreateClampedUniformKnots(1, 1),
            ControlPoints = [new Vec3(0, 0, 0), new Vec3(10, 0, 0)]
        };

        var prepared = CurveStretchSolver.Prepare(line);
        Assert.Equal(2, prepared.MaxHandles);

        var state = CurveStretchSolver.CreateInitialState(prepared);
        state = CurveStretchSolver.WithHandlePosition(state, 1, new Vec3(15, 5, 0));

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.True(Vec3.Distance(res.Curve!.ControlPoints[0], new Vec3(0, 0, 0)) < 1e-10);
        Assert.True(Vec3.Distance(res.Curve.ControlPoints[1], new Vec3(15, 5, 0)) < 1e-10);
    }

    [Fact]
    public void OverConstrainedSystem_FallsBackGracefullyToWeightedBestFit()
    {
        // Single-span cubic has 4 CVs. Add 4 handles + 1 tangent = 5 constraints > 4 CVs.
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);
        var baseSolve = CurveStretchSolver.Solve(prepared, state);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, baseSolve.Curve!, out state));
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, baseSolve.Curve!, out state));
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, baseSolve.Curve!, 1, true);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 1.5, 0.0));

        var res = CurveStretchSolver.Solve(prepared, state, priorityHandleIndex: 1);
        Assert.True(res.Success);
        Assert.True(res.IsOverConstrained);
        Assert.Equal(5, res.ConstraintCount);
        Assert.Equal(4, res.ControlPointCount);
        // Priority handle (weight 100) should stay very close to its target even in best-fit mode.
        Assert.True(Vec3.Distance(res.EvaluatedPositions[1], state.Handles[1].Position) < 0.05);
    }

    [Fact]
    public void CurvatureComb_OnQuarterCircle_MatchesExactRadiusAndOutwardNormal()
    {
        const double radius = 10.0;
        var arc = MakeRationalQuarterCircle(radius);
        var comb = CurveStretchSolver.SampleCurvatureComb(arc, 17);

        Assert.Equal(17, comb.Count);
        foreach (var pt in comb)
        {
            Assert.InRange(pt.Curvature, (1.0 / radius) - 1e-5, (1.0 / radius) + 1e-5);
            // Circle centered at origin in XY plane: outward normal must align with radial vector Position / radius.
            Vec3 expectedOutward = pt.Position / radius;
            Assert.True(Vec3.Dot(pt.Normal, expectedOutward) > 0.9999);
        }
    }
}
