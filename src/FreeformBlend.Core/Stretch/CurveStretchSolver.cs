using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Stretch;

/// <summary>
/// Pure-C# Alias 2026-style Curve Edit > Stretch solver for open NURBS curves (single-span, multi-span, rational or non-rational).
/// Preserves exact degree, knot vector, span count, and rational weights while computing minimum-energy variational
/// control-point displacements satisfying all handle positions and active per-handle tangent constraints.
/// Supports both Locked and Floating (interior handle re-parameterization) parameter modes and graceful
/// weighted least-squares fallback when constraints exceed available CV degrees of freedom.
/// </summary>
public static class CurveStretchSolver
{
    public const int MinHandles = 2;
    public const double MinHandleParamGap = 0.01;
    public const double MinTangentScale = 0.05;
    public const double MaxTangentScale = 5.0;

    private const double FirstOrderEnergyWeight = 0.01;
    private const double GoldenRatioConj = 0.6180339887498949;

    // 5-point Gauss-Legendre nodes and weights on [-1, 1] (exact for polynomials up to degree 9).
    private static readonly double[] GaussNodes =
    [
        -0.9061798459386640,
        -0.5384693101056831,
         0.0,
         0.5384693101056831,
         0.9061798459386640
    ];

    private static readonly double[] GaussWeights =
    [
        0.2369268850561891,
        0.4786286704993665,
        0.5688888888888889,
        0.4786286704993665,
        0.2369268850561891
    ];

    /// <summary>
    /// Precomputes curve domain metadata, arc length, and the exact variational fairing energy matrix E
    /// once at session initialization.
    /// </summary>
    public static CurveStretchPreparedCurve Prepare(BSplineCurveData originalCurve)
    {
        ArgumentNullException.ThrowIfNull(originalCurve);

        int deg = originalCurve.Degree;
        int n = originalCurve.Count;
        double[] knots = originalCurve.Knots;
        if (deg < 1 || n <= deg || knots.Length != n + deg + 1)
            throw new ArgumentException("Invalid B-Spline curve definition.", nameof(originalCurve));

        double tMin = knots[deg];
        double tMax = knots[n];
        double span = tMax - tMin;
        if (!double.IsFinite(span) || span <= 1e-14)
            throw new ArgumentException("Curve has degenerate knot domain.", nameof(originalCurve));

        double arcLength = EstimateArcLength(originalCurve, tMin, tMax);
        double chord = Vec3.Distance(originalCurve.ControlPoints[0], originalCurve.ControlPoints[^1]);
        double charLen = System.Math.Max(System.Math.Max(arcLength, chord), 1e-3);

        double[,] energy = AssembleEnergyMatrix(originalCurve, tMin, span, out double energyScale);

        return new CurveStretchPreparedCurve
        {
            OriginalCurve = CloneCurve(originalCurve),
            DomainMin = tMin,
            DomainMax = tMax,
            DomainSpan = span,
            ArcLength = arcLength,
            CharacteristicLength = charLen,
            EnergyMatrix = energy,
            EnergyScale = energyScale
        };
    }

    /// <summary>
    /// Creates the default Alias Stretch initial state with 2 handles at the start (u=0) and end (u=1) of the curve.
    /// </summary>
    public static CurveStretchState CreateInitialState(
        CurveStretchPreparedCurve prepared,
        CurveStretchParameterMode parameterMode = CurveStretchParameterMode.Locked)
    {
        ArgumentNullException.ThrowIfNull(prepared);

        prepared.EvaluateOriginal(0.0, out Vec3 p0, out Vec3 d0, out _);
        prepared.EvaluateOriginal(1.0, out Vec3 p1, out Vec3 d1, out _);

        double len0 = d0.Length > 1e-9 ? d0.Length : prepared.CharacteristicLength;
        double len1 = d1.Length > 1e-9 ? d1.Length : prepared.CharacteristicLength;

        var handles = new CurveStretchHandle[]
        {
            new()
            {
                Id = 1,
                Parameter = 0.0,
                Position = p0,
                TangentEnabled = false,
                TangentVector = d0.Length > 1e-9 ? d0 : Vec3.XAxis * len0,
                BaseTangentLength = len0
            },
            new()
            {
                Id = 2,
                Parameter = 1.0,
                Position = p1,
                TangentEnabled = false,
                TangentVector = d1.Length > 1e-9 ? d1 : Vec3.XAxis * len1,
                BaseTangentLength = len1
            }
        };

        return new CurveStretchState
        {
            ParameterMode = parameterMode,
            ActiveHandleIndex = 0,
            Handles = handles,
            NextHandleId = 3
        };
    }

    /// <summary>
    /// Inserts a new handle at the midpoint of the largest parameter gap between adjacent handles,
    /// anchored on <paramref name="currentCurve"/> so the curve shape does not jump.
    /// </summary>
    public static bool TryAddHandle(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        BSplineCurveData currentCurve,
        out CurveStretchState nextState)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);
        ArgumentNullException.ThrowIfNull(currentCurve);

        nextState = state;
        if (state.Handles.Count >= prepared.MaxHandles || state.Handles.Count < 2)
            return false;

        int bestInsertAfter = 0;
        double bestGap = -1.0;
        for (int i = 0; i < state.Handles.Count - 1; i++)
        {
            double gap = state.Handles[i + 1].Parameter - state.Handles[i].Parameter;
            if (gap > bestGap)
            {
                bestGap = gap;
                bestInsertAfter = i;
            }
        }

        if (bestGap < MinHandleParamGap * 1.5)
            return false;

        double newU = 0.5 * (state.Handles[bestInsertAfter].Parameter + state.Handles[bestInsertAfter + 1].Parameter);
        prepared.EvaluateCurveNormalized(currentCurve, newU, out Vec3 pos, out Vec3 tan);
        double baseLen = tan.Length > 1e-9 ? tan.Length : prepared.CharacteristicLength;

        var newHandle = new CurveStretchHandle
        {
            Id = state.NextHandleId,
            Parameter = newU,
            Position = pos,
            TangentEnabled = false,
            TangentVector = tan.Length > 1e-9 ? tan : Vec3.XAxis * baseLen,
            BaseTangentLength = baseLen
        };

        var list = new List<CurveStretchHandle>(state.Handles.Count + 1);
        for (int i = 0; i <= bestInsertAfter; i++)
            list.Add(state.Handles[i]);
        list.Add(newHandle);
        for (int i = bestInsertAfter + 1; i < state.Handles.Count; i++)
            list.Add(state.Handles[i]);

        nextState = state with
        {
            Handles = list,
            ActiveHandleIndex = bestInsertAfter + 1,
            NextHandleId = state.NextHandleId + 1
        };
        return true;
    }

    /// <summary>
    /// Removes an interior handle (preferring the active handle if interior, otherwise the last interior handle).
    /// Always preserves at least 2 handles.
    /// </summary>
    public static bool TryRemoveHandle(CurveStretchState state, out CurveStretchState nextState)
    {
        ArgumentNullException.ThrowIfNull(state);
        nextState = state;
        if (state.Handles.Count <= MinHandles)
            return false;

        int removeIdx = (state.ActiveHandleIndex > 0 && state.ActiveHandleIndex < state.Handles.Count - 1)
            ? state.ActiveHandleIndex
            : state.Handles.Count - 2;

        var list = new List<CurveStretchHandle>(state.Handles.Count - 1);
        for (int i = 0; i < state.Handles.Count; i++)
        {
            if (i != removeIdx)
                list.Add(state.Handles[i]);
        }

        int nextActive = System.Math.Clamp(
            state.ActiveHandleIndex >= removeIdx ? state.ActiveHandleIndex - 1 : state.ActiveHandleIndex,
            0,
            list.Count - 1);

        nextState = state with
        {
            Handles = list,
            ActiveHandleIndex = nextActive
        };
        return true;
    }

    /// <summary>
    /// Toggles per-handle tangent locking on <paramref name="handleIndex"/>. When enabling, samples the
    /// exact derivative from <paramref name="currentCurve"/> so toggling Tangent On causes zero curve jump.
    /// </summary>
    public static CurveStretchState SetHandleTangentEnabled(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        BSplineCurveData currentCurve,
        int handleIndex,
        bool enabled)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);
        ArgumentNullException.ThrowIfNull(currentCurve);

        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;

        var h = state.Handles[handleIndex];
        if (h.TangentEnabled == enabled)
            return state;

        CurveStretchHandle updated;
        if (enabled)
        {
            prepared.EvaluateCurveNormalized(currentCurve, h.Parameter, out _, out Vec3 tan);
            double baseLen = tan.Length > 1e-9 ? tan.Length : prepared.CharacteristicLength;
            updated = h with
            {
                TangentEnabled = true,
                TangentVector = tan.Length > 1e-9 ? tan : Vec3.XAxis * baseLen,
                BaseTangentLength = baseLen
            };
        }
        else
        {
            updated = h with { TangentEnabled = false };
        }

        return ReplaceHandle(state, handleIndex, updated);
    }

    /// <summary>
    /// Slides a handle along <paramref name="referenceCurve"/> (purple triangle manipulator), strictly preserving
    /// handle ordering and re-anchoring position (and tangent if locked) on the curve without jump.
    /// </summary>
    public static CurveStretchState SlideHandleParameter(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        int handleIndex,
        double targetNormalizedU,
        BSplineCurveData referenceCurve)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);
        ArgumentNullException.ThrowIfNull(referenceCurve);

        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;

        (double minU, double maxU) = GetValidParameterBounds(state.Handles, handleIndex);
        double clampedU = System.Math.Clamp(targetNormalizedU, minU, maxU);

        prepared.EvaluateCurveNormalized(referenceCurve, clampedU, out Vec3 pos, out Vec3 tan);
        double baseLen = tan.Length > 1e-9 ? tan.Length : prepared.CharacteristicLength;

        var existing = state.Handles[handleIndex];
        var updated = existing with
        {
            Parameter = clampedU,
            Position = pos,
            TangentVector = tan.Length > 1e-9 ? tan : existing.TangentVector,
            BaseTangentLength = baseLen
        };

        return ReplaceHandle(state, handleIndex, updated);
    }

    /// <summary>
    /// Returns the strict non-crossing [minU, maxU] parameter bounds for handle <paramref name="handleIndex"/>.
    /// </summary>
    public static (double MinU, double MaxU) GetValidParameterBounds(
        IReadOnlyList<CurveStretchHandle> handles,
        int handleIndex)
    {
        double gap = System.Math.Min(MinHandleParamGap, 0.25 / System.Math.Max(handles.Count, 2));
        double lo = handleIndex > 0 ? handles[handleIndex - 1].Parameter + gap : 0.0;
        double hi = handleIndex < handles.Count - 1 ? handles[handleIndex + 1].Parameter - gap : 1.0;
        if (lo > hi)
        {
            double mid = 0.5 * (lo + hi);
            return (mid, mid);
        }
        return (System.Math.Clamp(lo, 0.0, 1.0), System.Math.Clamp(hi, 0.0, 1.0));
    }

    /// <summary>
    /// Updates a handle's 3D target position.
    /// </summary>
    public static CurveStretchState WithHandlePosition(CurveStretchState state, int handleIndex, Vec3 newPosition)
    {
        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;
        return ReplaceHandle(state, handleIndex, state.Handles[handleIndex] with { Position = newPosition });
    }

    /// <summary>
    /// Updates a handle's target tangent vector (automatically enabling its tangent lock).
    /// </summary>
    public static CurveStretchState WithHandleTangent(CurveStretchState state, int handleIndex, Vec3 newTangent)
    {
        if (handleIndex < 0 || handleIndex >= state.Handles.Count || !newTangent.IsFinite || newTangent.Length <= 1e-12)
            return state;

        var h = state.Handles[handleIndex];
        double baseLen = h.BaseTangentLength > 1e-12 ? h.BaseTangentLength : newTangent.Length;
        return ReplaceHandle(state, handleIndex, h with
        {
            TangentEnabled = true,
            TangentVector = newTangent,
            BaseTangentLength = baseLen
        });
    }

    /// <summary>
    /// Scales the active handle's tangent magnitude relative to its base tangent length while preserving direction.
    /// </summary>
    public static CurveStretchState WithHandleTangentScale(CurveStretchState state, int handleIndex, double scale)
    {
        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;

        var h = state.Handles[handleIndex];
        if (!h.TangentVector.TryUnitize(out Vec3 dir))
            return state;

        double clamped = System.Math.Clamp(scale, MinTangentScale, MaxTangentScale);
        double baseLen = h.BaseTangentLength > 1e-12 ? h.BaseTangentLength : h.TangentVector.Length;
        return ReplaceHandle(state, handleIndex, h with
        {
            TangentEnabled = true,
            TangentVector = dir * (baseLen * clamped)
        });
    }

    /// <summary>
    /// Rotates a vector around an arbitrary unit axis using exact Rodrigues' rotation formula.
    /// </summary>
    public static Vec3 RotateAroundAxis(Vec3 vector, Vec3 unitAxis, double angleRadians)
    {
        if (!unitAxis.TryUnitize(out Vec3 k))
            return vector;

        double cosA = System.Math.Cos(angleRadians);
        double sinA = System.Math.Sin(angleRadians);
        return vector * cosA + Vec3.Cross(k, vector) * sinA + k * (Vec3.Dot(k, vector) * (1.0 - cosA));
    }

    /// <summary>
    /// Orients <paramref name="currentTangent"/> along ±<paramref name="axis"/> while preserving its magnitude.
    /// Chooses the nearer sign by dot product; if already aligned within 1 degree and <paramref name="flipIfAligned"/>
    /// is true, flips to the opposite sign so repeated clicks toggle direction.
    /// </summary>
    public static Vec3 OrientTangentAlongAxis(Vec3 currentTangent, Vec3 axis, bool flipIfAligned = true)
    {
        if (!axis.TryUnitize(out Vec3 uAxis))
            return currentTangent;

        double mag = currentTangent.Length;
        if (mag <= 1e-12)
            return uAxis;

        Vec3 uCur = currentTangent / mag;
        double dot = Vec3.Dot(uCur, uAxis);
        double sign = dot >= 0.0 ? 1.0 : -1.0;

        if (flipIfAligned && System.Math.Abs(dot) >= 0.99985) // within ~1 degree
            sign = -sign;

        return uAxis * (sign * mag);
    }

    /// <summary>
    /// Commits floated interior handle parameters back onto <paramref name="state"/> after a Floating drag completes.
    /// First and last handle parameters remain unchanged.
    /// </summary>
    public static CurveStretchState CommitEffectiveParameters(
        CurveStretchState state,
        IReadOnlyList<double> effectiveParameters)
    {
        if (effectiveParameters.Count != state.Handles.Count || state.Handles.Count <= 2)
            return state;

        bool changed = false;
        var list = new CurveStretchHandle[state.Handles.Count];
        for (int i = 0; i < state.Handles.Count; i++)
        {
            var h = state.Handles[i];
            if (i > 0 && i < state.Handles.Count - 1 &&
                System.Math.Abs(effectiveParameters[i] - h.Parameter) > 1e-9)
            {
                list[i] = h with { Parameter = effectiveParameters[i] };
                changed = true;
            }
            else
            {
                list[i] = h;
            }
        }

        return changed ? state with { Handles = list } : state;
    }

    /// <summary>
    /// Solves the stretched curve for the given <paramref name="state"/>.
    /// </summary>
    public static CurveStretchSolveResult Solve(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        int priorityHandleIndex = -1,
        bool priorityIsTangent = false,
        int curvatureCombSamples = 0)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);

        if (state.Handles.Count < MinHandles)
        {
            return new CurveStretchSolveResult
            {
                Success = false,
                ErrorMessage = "Curve Stretch requires at least 2 handles."
            };
        }

        int m = state.Handles.Count;
        var effectiveParams = new double[m];
        for (int i = 0; i < m; i++)
            effectiveParams[i] = System.Math.Clamp(state.Handles[i].Parameter, 0.0, 1.0);

        // Enforce monotonic non-crossing ordering defensively.
        double minGap = System.Math.Min(MinHandleParamGap * 0.25, 0.1 / System.Math.Max(m, 2));
        for (int i = 1; i < m; i++)
        {
            if (effectiveParams[i] < effectiveParams[i - 1] + minGap)
                effectiveParams[i] = System.Math.Min(1.0, effectiveParams[i - 1] + minGap);
        }

        int activeIdx = priorityHandleIndex >= 0 && priorityHandleIndex < m
            ? priorityHandleIndex
            : System.Math.Clamp(state.ActiveHandleIndex, 0, m - 1);

        // In Floating mode, optimize interior handle parameters (1 .. m-2) to minimize deformation energy.
        // First (0) and last (m-1) handles always remain locked per Autodesk Alias specification.
        if (state.ParameterMode == CurveStretchParameterMode.Floating && m > 2)
        {
            OptimizeFloatingInteriorParameters(prepared, state, effectiveParams, activeIdx, priorityIsTangent);
        }

        if (!TrySolveForParameters(
                prepared,
                state.Handles,
                effectiveParams,
                activeIdx,
                priorityIsTangent,
                out Vec3[] deltaCps,
                out double energy,
                out bool isOverConstrained,
                out int constraintCount))
        {
            return new CurveStretchSolveResult
            {
                Success = false,
                ErrorMessage = "Stretch linear solver failed to converge."
            };
        }

        int n = prepared.ControlPointCount;
        var origCps = prepared.OriginalCurve.ControlPoints;
        var newCps = new Vec3[n];
        double maxCvDisp = 0.0;
        for (int i = 0; i < n; i++)
        {
            Vec3 d = deltaCps[i];
            if (!d.IsFinite)
            {
                return new CurveStretchSolveResult
                {
                    Success = false,
                    ErrorMessage = "Non-finite control point displacement encountered."
                };
            }

            newCps[i] = origCps[i] + d;
            double len = d.Length;
            if (len > maxCvDisp)
                maxCvDisp = len;
        }

        var resultCurve = new BSplineCurveData
        {
            Degree = prepared.OriginalCurve.Degree,
            Knots = (double[])prepared.OriginalCurve.Knots.Clone(),
            ControlPoints = newCps,
            Weights = prepared.OriginalCurve.Weights is not null
                ? (double[])prepared.OriginalCurve.Weights.Clone()
                : null
        };

        // Evaluate actual handle positions, tangents, and constraint residuals.
        var evalPos = new Vec3[m];
        var evalTan = new Vec3[m];
        double maxPosErr = 0.0;
        double maxTanAngleErr = 0.0;

        for (int k = 0; k < m; k++)
        {
            prepared.EvaluateCurveNormalized(resultCurve, effectiveParams[k], out Vec3 p, out Vec3 d1);
            evalPos[k] = p;
            evalTan[k] = d1;

            double posErr = Vec3.Distance(p, state.Handles[k].Position);
            if (posErr > maxPosErr)
                maxPosErr = posErr;

            if (state.Handles[k].TangentEnabled)
            {
                double angErr = Vec3.AngleDegrees(d1, state.Handles[k].TangentVector);
                if (angErr > maxTanAngleErr)
                    maxTanAngleErr = angErr;
            }
        }

        double maxCrvDev = ComputeMaxCurveDeviation(prepared, resultCurve);
        IReadOnlyList<CurveStretchCombPoint> comb = curvatureCombSamples > 0
            ? SampleCurvatureComb(resultCurve, curvatureCombSamples)
            : Array.Empty<CurveStretchCombPoint>();

        return new CurveStretchSolveResult
        {
            Success = true,
            Curve = resultCurve,
            EffectiveParameters = effectiveParams,
            EvaluatedPositions = evalPos,
            EvaluatedTangents = evalTan,
            IsOverConstrained = isOverConstrained,
            ConstraintCount = constraintCount,
            ControlPointCount = n,
            MaxPositionError = maxPosErr,
            MaxTangentAngleErrorDeg = maxTanAngleErr,
            MaxCurveDeviation = maxCrvDev,
            MaxCvDisplacement = maxCvDisp,
            WasModified = maxCvDisp > 1e-9,
            DeformationEnergy = energy,
            CurvatureComb = comb
        };
    }

    /// <summary>
    /// Samples curvature comb points along any B-Spline/NURBS curve with outward normals (away from center of curvature).
    /// </summary>
    public static List<CurveStretchCombPoint> SampleCurvatureComb(BSplineCurveData curve, int sampleCount)
    {
        ArgumentNullException.ThrowIfNull(curve);

        int count = System.Math.Clamp(sampleCount, 8, 256);
        var result = new List<CurveStretchCombPoint>(count);
        double tMin = curve.Knots[curve.Degree];
        double tMax = curve.Knots[curve.Count];

        for (int i = 0; i < count; i++)
        {
            double frac = (double)i / (count - 1);
            double t = tMin + frac * (tMax - tMin);
            BSplineBasis.EvaluateCurveRational(curve, t, out Vec3 p, out Vec3 d1, out Vec3 d2);

            double speed = d1.Length;
            if (speed <= 1e-12)
            {
                result.Add(new CurveStretchCombPoint(p, Vec3.Zero, 0.0));
                continue;
            }

            Vec3 cross = Vec3.Cross(d1, d2);
            double crossLen = cross.Length;
            double kappa = crossLen / (speed * speed * speed);

            if (kappa <= 1e-12 || !double.IsFinite(kappa))
            {
                result.Add(new CurveStretchCombPoint(p, Vec3.Zero, 0.0));
                continue;
            }

            // Principal normal points toward center of curvature: (d1 x d2) x d1;
            // outward comb normal is the opposite direction: d1 x (d1 x d2).
            Vec3 outward = Vec3.Cross(d1, cross);
            if (!outward.TryUnitize(out Vec3 unitOutward))
            {
                result.Add(new CurveStretchCombPoint(p, Vec3.Zero, 0.0));
                continue;
            }

            result.Add(new CurveStretchCombPoint(p, unitOutward, kappa));
        }

        return result;
    }

    /// <summary>
    /// Optimizes interior handle parameters u_1 .. u_{m-2} in Floating mode via bounded coarse-bracket +
    /// golden-section coordinate descent to minimize variational deformation energy.
    /// </summary>
    private static void OptimizeFloatingInteriorParameters(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        double[] parameters,
        int priorityHandleIndex,
        bool priorityIsTangent)
    {
        int m = parameters.Length;
        double gap = System.Math.Min(MinHandleParamGap, 0.25 / System.Math.Max(m, 2));

        double EvalObjective(double[] candidateParams)
        {
            if (!TrySolveForParameters(
                    prepared,
                    state.Handles,
                    candidateParams,
                    priorityHandleIndex,
                    priorityIsTangent,
                    out _,
                    out double energy,
                    out _,
                    out _))
            {
                return double.PositiveInfinity;
            }

            return energy;
        }

        // Two coordinate sweeps converge tightly for typical 1..5 interior handles.
        const int maxSweeps = 2;
        const int coarseSamples = 11;
        const int goldenIters = 10;

        for (int sweep = 0; sweep < maxSweeps; sweep++)
        {
            double maxMove = 0.0;

            for (int k = 1; k < m - 1; k++)
            {
                double lo = parameters[k - 1] + gap;
                double hi = parameters[k + 1] - gap;
                if (hi <= lo + 1e-6)
                    continue;

                double currentU = System.Math.Clamp(parameters[k], lo, hi);
                double bestU = currentU;
                parameters[k] = currentU;
                double bestObj = EvalObjective(parameters);

                // Seed 1: closest point on original curve to handle target position (handles large tangential slides).
                double closestU = FindClosestOriginalParamInInterval(prepared, state.Handles[k].Position, lo, hi);
                parameters[k] = closestU;
                double closestObj = EvalObjective(parameters);
                if (closestObj < bestObj)
                {
                    bestObj = closestObj;
                    bestU = closestU;
                }

                // Seed 2: uniform coarse scan over [lo, hi] to guarantee global basin selection.
                double step = (hi - lo) / (coarseSamples - 1);
                for (int s = 0; s < coarseSamples; s++)
                {
                    double u = lo + s * step;
                    parameters[k] = u;
                    double obj = EvalObjective(parameters);
                    if (obj < bestObj)
                    {
                        bestObj = obj;
                        bestU = u;
                    }
                }

                // Bounded golden-section refinement around bestU.
                double a = System.Math.Max(lo, bestU - step);
                double b = System.Math.Min(hi, bestU + step);
                double c = b - GoldenRatioConj * (b - a);
                double d = a + GoldenRatioConj * (b - a);

                parameters[k] = c;
                double fc = EvalObjective(parameters);
                parameters[k] = d;
                double fd = EvalObjective(parameters);

                for (int it = 0; it < goldenIters; it++)
                {
                    if (fc < fd)
                    {
                        b = d;
                        d = c;
                        fd = fc;
                        c = b - GoldenRatioConj * (b - a);
                        parameters[k] = c;
                        fc = EvalObjective(parameters);
                    }
                    else
                    {
                        a = c;
                        c = d;
                        fc = fd;
                        d = a + GoldenRatioConj * (b - a);
                        parameters[k] = d;
                        fd = EvalObjective(parameters);
                    }
                }

                double refinedU = 0.5 * (a + b);
                parameters[k] = refinedU;
                double refinedObj = EvalObjective(parameters);
                if (refinedObj < bestObj)
                {
                    bestU = refinedU;
                }

                maxMove = System.Math.Max(maxMove, System.Math.Abs(bestU - currentU));
                parameters[k] = bestU;
            }

            if (maxMove < 1e-5)
                break;
        }
    }

    private static double FindClosestOriginalParamInInterval(
        CurveStretchPreparedCurve prepared,
        Vec3 targetPos,
        double lo,
        double hi)
    {
        const int steps = 16;
        double bestU = 0.5 * (lo + hi);
        double bestDistSq = double.MaxValue;

        for (int i = 0; i <= steps; i++)
        {
            double u = lo + (hi - lo) * i / steps;
            prepared.EvaluateOriginal(u, out Vec3 p, out _, out _);
            double dSq = (p - targetPos).LengthSquared;
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestU = u;
            }
        }

        return bestU;
    }

    /// <summary>
    /// Core translation-invariant variational solver for a fixed parameter vector:
    /// - Exact KKT saddle-point solve when r &lt;= n and constraints are linearly independent.
    /// - Automatic weighted damped least-squares fallback when over-constrained (r &gt; n) or near-singular.
    /// </summary>
    private static bool TrySolveForParameters(
        CurveStretchPreparedCurve prepared,
        IReadOnlyList<CurveStretchHandle> handles,
        double[] parameters,
        int priorityHandleIndex,
        bool priorityIsTangent,
        out Vec3[] deltaCps,
        out double deformationEnergy,
        out bool isOverConstrained,
        out int constraintCount)
    {
        int n = prepared.ControlPointCount;
        int m = handles.Count;

        // Count total vector constraints (1 per handle position + 1 per enabled tangent).
        int r = m;
        for (int k = 0; k < m; k++)
        {
            if (handles[k].TangentEnabled)
                r++;
        }

        constraintCount = r;
        isOverConstrained = r > n;

        var aMat = new double[r, n];
        var dq = new Vec3[r];
        var weights = new double[r];
        var isPositionRow = new bool[r];

        Span<double> r0 = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> r1 = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> r2 = Span<double>.Empty;

        Vec3 meanPosDelta = Vec3.Zero;
        int row = 0;
        for (int k = 0; k < m; k++)
        {
            double u = parameters[k];
            bool needTan = handles[k].TangentEnabled;

            EvaluateRationalBasisNormalized(prepared, u, needTan ? 1 : 0, r0, r1, r2);
            prepared.EvaluateOriginal(u, out Vec3 p0, out Vec3 d10, out _);

            Vec3 dp = handles[k].Position - p0;
            meanPosDelta += dp;

            for (int i = 0; i < n; i++)
                aMat[row, i] = r0[i];
            dq[row] = dp;
            isPositionRow[row] = true;
            weights[row] = (k == priorityHandleIndex && !priorityIsTangent) ? 100.0 : 10.0;
            row++;

            if (needTan)
            {
                for (int i = 0; i < n; i++)
                    aMat[row, i] = r1[i];
                dq[row] = handles[k].TangentVector - d10;
                isPositionRow[row] = false;
                // Scale tangent constraint weight to match normalized derivative sensitivity.
                weights[row] = (k == priorityHandleIndex && priorityIsTangent) ? 25.0 : 2.5;
                row++;
            }
        }

        meanPosDelta /= m;

        // Subtract mean position delta so pure translations incur zero energy and zero conditioning loss.
        var shiftedDq = new Vec3[r];
        for (int i = 0; i < r; i++)
            shiftedDq[i] = isPositionRow[i] ? (dq[i] - meanPosDelta) : dq[i];

        Vec3[]? shiftedDelta = null;

        if (!isOverConstrained)
        {
            shiftedDelta = TrySolveExactKkt(prepared.EnergyMatrix, aMat, shiftedDq, n, r);
            if (shiftedDelta is null)
                isOverConstrained = true;
        }

        if (shiftedDelta is null)
        {
            shiftedDelta = TrySolveWeightedLeastSquares(
                prepared.EnergyMatrix,
                prepared.EnergyScale,
                aMat,
                shiftedDq,
                weights,
                n,
                r);
        }

        if (shiftedDelta is null)
        {
            deltaCps = Array.Empty<Vec3>();
            deformationEnergy = double.PositiveInfinity;
            return false;
        }

        deltaCps = new Vec3[n];
        for (int i = 0; i < n; i++)
            deltaCps[i] = shiftedDelta[i] + meanPosDelta;

        // Compute quadratic fairing energy + residual penalty (for Floating objective consistency).
        double energy = ComputeQuadraticEnergy(prepared.EnergyMatrix, shiftedDelta, n);
        if (isOverConstrained)
        {
            double residPen = 0.0;
            for (int i = 0; i < r; i++)
            {
                Vec3 pred = Vec3.Zero;
                for (int j = 0; j < n; j++)
                {
                    double aij = aMat[i, j];
                    if (aij != 0.0)
                        pred += shiftedDelta[j] * aij;
                }
                Vec3 diff = pred - shiftedDq[i];
                residPen += weights[i] * diff.LengthSquared;
            }
            energy += residPen * System.Math.Max(prepared.EnergyScale, 1.0) * 1e3;
        }

        deformationEnergy = energy;
        return true;
    }

    private static Vec3[]? TrySolveExactKkt(
        double[,] energyMatrix,
        double[,] aMat,
        Vec3[] shiftedDq,
        int n,
        int r)
    {
        int dim = n + r;
        var kkt = new double[dim, dim];
        var rhs = new double[dim, 3];

        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
                kkt[i, j] = energyMatrix[i, j];
        }

        for (int k = 0; k < r; k++)
        {
            int rowIdx = n + k;
            for (int j = 0; j < n; j++)
            {
                double val = aMat[k, j];
                kkt[rowIdx, j] = val;
                kkt[j, rowIdx] = val;
            }

            rhs[rowIdx, 0] = shiftedDq[k].X;
            rhs[rowIdx, 1] = shiftedDq[k].Y;
            rhs[rowIdx, 2] = shiftedDq[k].Z;
        }

        try
        {
            double[,] sol = DenseLinearSolver.SolveMultiRhs(kkt, rhs, pivotTolerance: 1e-11);
            var result = new Vec3[n];
            for (int i = 0; i < n; i++)
            {
                Vec3 v = new(sol[i, 0], sol[i, 1], sol[i, 2]);
                if (!v.IsFinite)
                    return null;
                result[i] = v;
            }
            return result;
        }
        catch
        {
            return null;
        }
    }

    private static Vec3[]? TrySolveWeightedLeastSquares(
        double[,] energyMatrix,
        double energyScale,
        double[,] aMat,
        Vec3[] shiftedDq,
        double[] weights,
        int n,
        int r)
    {
        var lhs = new double[n, n];
        var rhs = new double[n, 3];

        // Small fairing regularization scaled relative to energyScale so constraints dominate smoothly.
        double lambda = 1e-4 / System.Math.Max(energyScale, 1e-6);

        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
                lhs[i, j] = lambda * energyMatrix[i, j];
        }

        for (int k = 0; k < r; k++)
        {
            double w = weights[k];
            Vec3 q = shiftedDq[k];
            for (int i = 0; i < n; i++)
            {
                double wi = w * aMat[k, i];
                if (wi == 0.0)
                    continue;

                rhs[i, 0] += wi * q.X;
                rhs[i, 1] += wi * q.Y;
                rhs[i, 2] += wi * q.Z;

                for (int j = i; j < n; j++)
                {
                    double aj = aMat[k, j];
                    if (aj != 0.0)
                        lhs[i, j] += wi * aj;
                }
            }
        }

        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
                lhs[j, i] = lhs[i, j];
            lhs[i, i] += 1e-11;
        }

        try
        {
            double[,] sol = DenseLinearSolver.SolveMultiRhs(lhs, rhs, pivotTolerance: 1e-13);
            var result = new Vec3[n];
            for (int i = 0; i < n; i++)
            {
                Vec3 v = new(sol[i, 0], sol[i, 1], sol[i, 2]);
                if (!v.IsFinite)
                    return null;
                result[i] = v;
            }
            return result;
        }
        catch
        {
            return null;
        }
    }

    private static double ComputeQuadraticEnergy(double[,] energyMatrix, Vec3[] delta, int n)
    {
        double sum = 0.0;
        for (int i = 0; i < n; i++)
        {
            Vec3 di = delta[i];
            for (int j = 0; j < n; j++)
            {
                double eij = energyMatrix[i, j];
                if (eij != 0.0)
                    sum += eij * Vec3.Dot(di, delta[j]);
            }
        }
        return 0.5 * System.Math.Max(0.0, sum);
    }

    /// <summary>
    /// Assembles exact E = E_2 + alpha * E_1 (or E_1 for degree 1) by 5-point Gauss-Legendre quadrature
    /// over every non-zero knot span in normalized parameter space u in [0, 1].
    /// </summary>
    private static double[,] AssembleEnergyMatrix(
        BSplineCurveData curve,
        double tMin,
        double domainSpan,
        out double energyScale)
    {
        int deg = curve.Degree;
        int n = curve.Count;
        double[] knots = curve.Knots;
        bool useSecondDeriv = deg >= 2;
        int maxDeriv = useSecondDeriv ? 2 : 1;

        var eMat = new double[n, n];
        var tmpPrepared = new CurveStretchPreparedCurve
        {
            OriginalCurve = curve,
            DomainMin = tMin,
            DomainMax = tMin + domainSpan,
            DomainSpan = domainSpan,
            ArcLength = 1.0,
            CharacteristicLength = 1.0,
            EnergyMatrix = eMat,
            EnergyScale = 1.0
        };

        Span<double> r0 = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> r1 = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> r2 = n <= 64 ? stackalloc double[n] : new double[n];

        for (int spanIdx = deg; spanIdx < n; spanIdx++)
        {
            double a = (knots[spanIdx] - tMin) / domainSpan;
            double b = (knots[spanIdx + 1] - tMin) / domainSpan;
            double h = b - a;
            if (h <= 1e-13)
                continue;

            double halfH = 0.5 * h;
            double mid = 0.5 * (a + b);

            for (int g = 0; g < GaussNodes.Length; g++)
            {
                double u = mid + halfH * GaussNodes[g];
                double w = halfH * GaussWeights[g];

                EvaluateRationalBasisNormalized(tmpPrepared, u, maxDeriv, r0, r1, r2);

                int iStart = System.Math.Max(0, spanIdx - deg);
                int iEnd = System.Math.Min(n - 1, spanIdx);

                for (int i = iStart; i <= iEnd; i++)
                {
                    double d1i = r1[i];
                    double d2i = useSecondDeriv ? r2[i] : 0.0;
                    for (int j = i; j <= iEnd; j++)
                    {
                        double contrib = useSecondDeriv
                            ? (d2i * r2[j] + FirstOrderEnergyWeight * d1i * r1[j])
                            : (d1i * r1[j]);
                        eMat[i, j] += w * contrib;
                    }
                }
            }
        }

        double trace = 0.0;
        for (int i = 0; i < n; i++)
        {
            trace += eMat[i, i];
            for (int j = i + 1; j < n; j++)
                eMat[j, i] = eMat[i, j];
        }

        energyScale = System.Math.Max(trace / System.Math.Max(n, 1), 1e-6);
        return eMat;
    }

    /// <summary>
    /// Evaluates full rational (or polynomial) basis vector R(u) and normalized derivatives dR/du, d2R/du2
    /// at normalized parameter u in [0, 1] using the exact rational quotient rule.
    /// </summary>
    private static void EvaluateRationalBasisNormalized(
        CurveStretchPreparedCurve prepared,
        double normalizedU,
        int maxDeriv,
        Span<double> r0,
        Span<double> r1,
        Span<double> r2)
    {
        var curve = prepared.OriginalCurve;
        int deg = curve.Degree;
        int n = curve.Count;
        double[] knots = curve.Knots;

        r0.Clear();
        if (maxDeriv >= 1) r1.Clear();
        if (maxDeriv >= 2) r2.Clear();

        double t = prepared.ToDomainParameter(normalizedU);
        int span = BSplineBasis.FindSpan(n, deg, knots, t);
        int stride = deg + 1;
        int bufLen = (maxDeriv + 1) * stride;
        Span<double> ders = bufLen <= 128 ? stackalloc double[bufLen] : new double[bufLen];
        BSplineBasis.EvaluateBasisDerivativesInto(span, t, deg, knots, maxDeriv, ders);

        double s1 = prepared.DomainSpan;
        double s2 = s1 * s1;
        int start = span - deg;

        if (!curve.IsRational || curve.Weights is null)
        {
            for (int j = 0; j <= deg; j++)
            {
                int idx = start + j;
                r0[idx] = ders[j];
                if (maxDeriv >= 1) r1[idx] = ders[stride + j] * s1;
                if (maxDeriv >= 2) r2[idx] = ders[2 * stride + j] * s2;
            }
            return;
        }

        double[] weights = curve.Weights;
        double w0 = 0.0, w1 = 0.0, w2 = 0.0;
        for (int j = 0; j <= deg; j++)
        {
            double wj = weights[start + j];
            w0 += wj * ders[j];
            if (maxDeriv >= 1) w1 += wj * (ders[stride + j] * s1);
            if (maxDeriv >= 2) w2 += wj * (ders[2 * stride + j] * s2);
        }

        double invW = System.Math.Abs(w0) > 1e-14 ? 1.0 / w0 : 1.0;
        for (int j = 0; j <= deg; j++)
        {
            int idx = start + j;
            double wj = weights[idx];
            double b0 = ders[j] * wj;
            double ri0 = b0 * invW;
            r0[idx] = ri0;

            if (maxDeriv >= 1)
            {
                double b1 = ders[stride + j] * s1 * wj;
                double ri1 = (b1 - ri0 * w1) * invW;
                r1[idx] = ri1;

                if (maxDeriv >= 2)
                {
                    double b2 = ders[2 * stride + j] * s2 * wj;
                    r2[idx] = (b2 - 2.0 * ri1 * w1 - ri0 * w2) * invW;
                }
            }
        }
    }

    private static double EstimateArcLength(BSplineCurveData curve, double tMin, double tMax)
    {
        const int steps = 64;
        double length = 0.0;
        BSplineBasis.EvaluateCurveRational(curve, tMin, out Vec3 prev, out _, out _);
        for (int i = 1; i <= steps; i++)
        {
            double t = tMin + (tMax - tMin) * i / steps;
            BSplineBasis.EvaluateCurveRational(curve, t, out Vec3 pt, out _, out _);
            length += Vec3.Distance(prev, pt);
            prev = pt;
        }
        return length;
    }

    private static double ComputeMaxCurveDeviation(CurveStretchPreparedCurve prepared, BSplineCurveData stretched)
    {
        const int samples = 65;
        double maxDev = 0.0;
        for (int i = 0; i < samples; i++)
        {
            double u = (double)i / (samples - 1);
            prepared.EvaluateOriginal(u, out Vec3 p0, out _, out _);
            prepared.EvaluateCurveNormalized(stretched, u, out Vec3 p1, out _);
            double d = Vec3.Distance(p0, p1);
            if (d > maxDev)
                maxDev = d;
        }
        return maxDev;
    }

    private static CurveStretchState ReplaceHandle(
        CurveStretchState state,
        int index,
        CurveStretchHandle replacement)
    {
        var list = new CurveStretchHandle[state.Handles.Count];
        for (int i = 0; i < state.Handles.Count; i++)
            list[i] = i == index ? replacement : state.Handles[i];
        return state with { Handles = list };
    }

    private static BSplineCurveData CloneCurve(BSplineCurveData src) => new()
    {
        Degree = src.Degree,
        Knots = (double[])src.Knots.Clone(),
        ControlPoints = (Vec3[])src.ControlPoints.Clone(),
        Weights = src.Weights is not null ? (double[])src.Weights.Clone() : null
    };
}
