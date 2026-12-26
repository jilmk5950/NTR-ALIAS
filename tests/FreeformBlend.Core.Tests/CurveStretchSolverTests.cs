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

    private static BSplineCurveData MakeDegree6StraightLine()
    {
        var cps = new Vec3[7];
        for (int i = 0; i < 7; i++)
            cps[i] = new Vec3(i * 2.0, 0.0, 0.0);

        return new BSplineCurveData
        {
            Degree = 6,
            Knots = BSplineBasis.CreateClampedUniformKnots(6, 1),
            ControlPoints = cps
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
        Assert.NotNull(state.CurrentCurve);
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
    public void AddAndRemoveHandles_RedistributeUniformly_WithZeroCurveChange_AndClearStaleTangents()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        // Stretch end, commit, enable tangent on H0.
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(2.0, 1.0, 0.0));
        var beforeAdd = CurveStretchSolver.Solve(prepared, state);
        Assert.True(beforeAdd.Success);
        state = CurveStretchSolver.CommitSolvedCurve(prepared, state, beforeAdd);
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 0, enabled: true);

        // + Handles -> 3 handles uniformly at 0, 0.5, 1; stale tangent cleared; 0 CV change.
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        Assert.Equal(3, state.Handles.Count);
        Assert.Equal(0.0, state.Handles[0].Parameter, 12);
        Assert.Equal(0.5, state.Handles[1].Parameter, 12);
        Assert.Equal(1.0, state.Handles[2].Parameter, 12);
        Assert.All(state.Handles, h => Assert.False(h.TangentEnabled));

        var afterAdd3 = CurveStretchSolver.Solve(prepared, state);
        Assert.True(afterAdd3.Success);
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(beforeAdd.Curve!.ControlPoints[i], afterAdd3.Curve!.ControlPoints[i]) < 1e-12);

        // + Handles -> 4 handles uniformly at 0, 1/3, 2/3, 1 (degree 3 + 1 = 4); 5th rejected.
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        Assert.Equal(4, state.Handles.Count);
        Assert.Equal(0.0, state.Handles[0].Parameter, 12);
        Assert.Equal(1.0 / 3.0, state.Handles[1].Parameter, 12);
        Assert.Equal(2.0 / 3.0, state.Handles[2].Parameter, 12);
        Assert.Equal(1.0, state.Handles[3].Parameter, 12);
        Assert.False(CurveStretchSolver.TryAddHandle(prepared, state, out _));

        // - Handles -> 3 handles back at 0, 0.5, 1 with 0 CV change.
        Assert.True(CurveStretchSolver.TryRemoveHandle(prepared, state, out state));
        Assert.Equal(3, state.Handles.Count);
        Assert.Equal(0.5, state.Handles[1].Parameter, 12);
        var afterRemove3 = CurveStretchSolver.Solve(prepared, state);
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(beforeAdd.Curve!.ControlPoints[i], afterRemove3.Curve!.ControlPoints[i]) < 1e-12);

        // - Handles -> 2 handles; below 2 rejected.
        Assert.True(CurveStretchSolver.TryRemoveHandle(prepared, state, out state));
        Assert.Equal(2, state.Handles.Count);
        Assert.False(CurveStretchSolver.TryRemoveHandle(prepared, state, out _));
    }

    [Fact]
    public void IncrementalEdits_SlidePurpleTriangle_ZeroCurveChange()
    {
        var curve = MakeDegree6StraightLine();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));

        // Pull middle handle up into an arch and commit.
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 3.0, 0.0));
        var archSolve = CurveStretchSolver.Solve(prepared, state);
        Assert.True(archSolve.Success);
        state = CurveStretchSolver.CommitSolvedCurve(prepared, state, archSolve);

        // Slide middle handle purple triangle from u=0.5 to u=0.25 -> curve CVs must not move at all.
        state = CurveStretchSolver.SlideHandleParameter(prepared, state, 1, 0.25);
        Assert.Equal(0.25, state.Handles[1].Parameter, 12);

        var afterSlide = CurveStretchSolver.Solve(prepared, state);
        Assert.True(afterSlide.Success);
        Assert.True(afterSlide.WasModified); // still modified relative to OriginalCurve
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(archSolve.Curve!.ControlPoints[i], afterSlide.Curve!.ControlPoints[i]) < 1e-12);
    }

    [Fact]
    public void TangentOff_PreservesDeformedCurveShape_WithoutRebound()
    {
        var curve = MakeDegree6StraightLine();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));

        // Enable tangent on middle handle, rotate by 30 deg around Z, solve & commit.
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 1, enabled: true);
        Vec3 rotated = CurveStretchSolver.RotateAroundAxis(state.Handles[1].TangentVector, Vec3.ZAxis, System.Math.PI / 6.0);
        state = CurveStretchSolver.WithHandleTangent(state, 1, rotated);
        var bentSolve = CurveStretchSolver.Solve(prepared, state, priorityHandleIndex: 1, priorityIsTangent: true);
        Assert.True(bentSolve.Success);
        state = CurveStretchSolver.CommitSolvedCurve(prepared, state, bentSolve);

        // Turn Tangent Off -> curve shape must stay 100% preserved (no rebound!).
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 1, enabled: false);
        Assert.False(state.Handles[1].TangentEnabled);

        var afterOff = CurveStretchSolver.Solve(prepared, state);
        Assert.True(afterOff.Success);
        Assert.True(afterOff.WasModified);
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(bentSolve.Curve!.ControlPoints[i], afterOff.Curve!.ControlPoints[i]) < 1e-12);
    }

    [Fact]
    public void SingleDragRoundTrip_ReturnsExactStartCurve()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var dragStartState = CurveStretchSolver.CreateInitialState(prepared);
        var dragStartCurve = dragStartState.CurrentCurve!;

        // Simulate dragging out far, then dragging back to original start position against fixed dragStartCurve.
        var draggedOut = CurveStretchSolver.WithHandlePosition(dragStartState, 1, dragStartState.Handles[1].Position + new Vec3(5.0, -4.0, 2.0));
        var outRes = CurveStretchSolver.Solve(prepared, dragStartCurve, draggedOut);
        Assert.True(outRes.Success);
        Assert.True(outRes.WasModified);

        var draggedBack = CurveStretchSolver.WithHandlePosition(dragStartState, 1, dragStartState.Handles[1].Position);
        var backRes = CurveStretchSolver.Solve(prepared, dragStartCurve, draggedBack);
        Assert.True(backRes.Success);
        for (int i = 0; i < curve.Count; i++)
            Assert.True(Vec3.Distance(dragStartCurve.ControlPoints[i], backRes.Curve!.ControlPoints[i]) < 1e-12);
    }

    [Fact]
    public void PerHandleTangentLock_PersistsAcrossHandleSwitch_AndMatchesExactDirectionAndScale()
    {
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 0, enabled: true);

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

        Assert.True(Vec3.Distance(res.EvaluatedTangents[0], state.Handles[0].TangentVector) < 1e-8);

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
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        Assert.Equal(3, state.Handles.Count);

        prepared.EvaluateOriginal(0.72, out Vec3 pointAt072, out _, out _);
        var lockedState = CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Locked }, 1, pointAt072);
        var floatingState = lockedState with { ParameterMode = CurveStretchParameterMode.Floating };

        var lockedRes = CurveStretchSolver.Solve(prepared, lockedState);
        var floatingRes = CurveStretchSolver.Solve(prepared, floatingState);

        Assert.True(lockedRes.Success);
        Assert.True(floatingRes.Success);

        Assert.True(lockedRes.MaxCvDisplacement > 0.5);
        Assert.True(lockedRes.DeformationEnergy > 1.0);

        Assert.InRange(floatingRes.EffectiveParameters[1], 0.715, 0.725);
        Assert.Equal(0.0, floatingRes.EffectiveParameters[0], 12);
        Assert.Equal(1.0, floatingRes.EffectiveParameters[2], 12);
        Assert.True(floatingRes.MaxCvDisplacement < 1e-2);
        Assert.True(floatingRes.DeformationEnergy < lockedRes.DeformationEnergy * 1e-4);
    }

    [Fact]
    public void FloatingMode_WithTangentOn_PreservesDirectionAndLowerEnergyOnLateralDrag()
    {
        var curve = MakeDegree6StraightLine();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared, CurveStretchParameterMode.Floating);
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));

        // Create an arch and commit.
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 2.5, 0.0));
        var arch = CurveStretchSolver.Solve(prepared, state);
        state = CurveStretchSolver.CommitSolvedCurve(prepared, state, arch);

        // Enable tangent on middle handle and drag laterally to the right.
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 1, enabled: true);
        Vec3 targetPos = state.Handles[1].Position + new Vec3(2.8, -0.3, 0.0);

        var lockedRes = CurveStretchSolver.Solve(
            prepared,
            CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Locked }, 1, targetPos),
            priorityHandleIndex: 1,
            priorityIsTangent: false);
        var floatingRes = CurveStretchSolver.Solve(
            prepared,
            CurveStretchSolver.WithHandlePosition(state with { ParameterMode = CurveStretchParameterMode.Floating }, 1, targetPos),
            priorityHandleIndex: 1,
            priorityIsTangent: false);

        Assert.True(lockedRes.Success);
        Assert.True(floatingRes.Success);
        Assert.Equal(0.0, floatingRes.EffectiveParameters[0], 12);
        Assert.Equal(1.0, floatingRes.EffectiveParameters[2], 12);
        Assert.True(floatingRes.EffectiveParameters[1] > 0.55); // floated rightward
        Assert.True(floatingRes.MaxPositionError < 1e-8);
        Assert.True(floatingRes.MaxTangentAngleErrorDeg < 1e-4);
        Assert.True(floatingRes.DeformationEnergy < lockedRes.DeformationEnergy);
    }

    [Fact]
    public void FloatingMode_OffCurveDrag_HasLowerOrEqualEnergyThanLocked_AndKeepsEndsLocked()
    {
        var curve = MakeMultiSpanCubicNonUnitDomain();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared, CurveStretchParameterMode.Locked);
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));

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

        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 0, true);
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

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 1, true);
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
        var curve = MakeCubicSingleSpan();
        var prepared = CurveStretchSolver.Prepare(curve);
        var state = CurveStretchSolver.CreateInitialState(prepared);

        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));
        state = CurveStretchSolver.SetHandleTangentEnabled(prepared, state, 1, true);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 1.5, 0.0));

        var res = CurveStretchSolver.Solve(prepared, state, priorityHandleIndex: 1);
        Assert.True(res.Success);
        Assert.True(res.IsOverConstrained);
        Assert.Equal(5, res.ConstraintCount);
        Assert.Equal(4, res.ControlPointCount);
        Assert.True(Vec3.Distance(res.EvaluatedPositions[1], state.Handles[1].Position) < 0.05);
    }

    [Fact]
    public void Degree5_ThreeHandles_LeftUpDrag_HasUniformCvAcceleration_AndZeroCurvatureReversal()
    {
        // Reproduces exact Alias benchmark: Degree 5 single-span straight line (6 CVs),
        // 3 handles at u=0, 0.5, 1, dragging middle handle left & up in Locked mode.
        var cps = new Vec3[6];
        for (int i = 0; i < 6; i++)
            cps[i] = new Vec3(i * 20.0, i * 4.0, 0.0);

        var line = new BSplineCurveData
        {
            Degree = 5,
            Knots = BSplineBasis.CreateClampedUniformKnots(5, 1),
            ControlPoints = cps
        };

        var prepared = CurveStretchSolver.Prepare(line);
        var state = CurveStretchSolver.CreateInitialState(prepared, CurveStretchParameterMode.Locked);
        Assert.True(CurveStretchSolver.TryAddHandle(prepared, state, out state));

        Vec3 deltaMid = new(-18.0, 8.0, 0.0);
        state = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + deltaMid);

        var res = CurveStretchSolver.Solve(prepared, state);
        Assert.True(res.Success);
        Assert.NotNull(res.Curve);
        Assert.True(res.MaxPositionError < 1e-10);

        var outCps = res.Curve!.ControlPoints;

        // 1. Exact quadratic degree-elevated displacement: second difference P_{i+2} - 2*P_{i+1} + P_i is constant!
        Vec3 expectedSecondDiff = deltaMid * (-0.4); // -2/5 * deltaMid
        for (int i = 0; i < 4; i++)
        {
            Vec3 secondDiff = outCps[i + 2] - outCps[i + 1] * 2.0 + outCps[i];
            Assert.True(Vec3.Distance(secondDiff, expectedSecondDiff) < 1e-9,
                $"Second diff {i} expected {expectedSecondDiff}, got {secondDiff}");
        }

        // 2. Consecutive CV edge lengths and chord projections accelerate strictly monotonically from left to right.
        Vec3 chordDir = (cps[^1] - cps[0]).UnitizeOrDefault(Vec3.XAxis);
        double prevEdgeLen = 0.0;
        double prevChordStep = 0.0;
        for (int i = 0; i < 5; i++)
        {
            Vec3 edge = outCps[i + 1] - outCps[i];
            double edgeLen = edge.Length;
            double chordStep = Vec3.Dot(edge, chordDir);
            Assert.True(edgeLen > prevEdgeLen,
                $"Expected strictly increasing CV spacing at edge {i}: {edgeLen:F4} <= {prevEdgeLen:F4}");
            Assert.True(chordStep > prevChordStep,
                $"Expected strictly increasing chord spacing at edge {i}: {chordStep:F4} <= {prevChordStep:F4}");
            prevEdgeLen = edgeLen;
            prevChordStep = chordStep;
        }

        // 3. Zero curvature sign reversal anywhere along the curve (all 101 samples strictly same sign!).
        for (int s = 0; s <= 100; s++)
        {
            double u = s / 100.0;
            BSplineBasis.EvaluateCurveRational(res.Curve, u, out _, out Vec3 d1, out Vec3 d2);
            double signedCrossZ = Vec3.Cross(d1, d2).Z;
            Assert.True(signedCrossZ < -1e-6,
                $"Curvature sign reversal detected at u={u:F2}: crossZ={signedCrossZ:E4}");
        }

        // 4. Even under aggressive steep left-up pull (-18, +14), curvature still has zero sign reversal everywhere.
        var steepState = CurveStretchSolver.WithHandlePosition(state, 1, state.Handles[1].Position + new Vec3(0.0, 6.0, 0.0));
        var steepRes = CurveStretchSolver.Solve(prepared, line, steepState);
        Assert.True(steepRes.Success);
        for (int s = 0; s <= 100; s++)
        {
            double u = s / 100.0;
            BSplineBasis.EvaluateCurveRational(steepRes.Curve!, u, out _, out Vec3 d1, out Vec3 d2);
            Assert.True(Vec3.Cross(d1, d2).Z < -1e-6,
                $"Steep pull curvature reversal detected at u={u:F2}");
        }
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
            Vec3 expectedOutward = pt.Position / radius;
            Assert.True(Vec3.Dot(pt.Normal, expectedOutward) > 0.9999);
        }
    }
}
