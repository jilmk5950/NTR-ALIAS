using System;
using System.Collections.Generic;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Stretch;

/// <summary>
/// Pure-C# Alias 2026-style Curve Edit > Stretch solver for open NURBS curves (single-span, multi-span, rational or non-rational).
/// Uses an incremental live-curve architecture matching Alias reference behavior:
/// - Each drag solves relative to the drag-start curve snapshot (zero frame-to-frame drift on round-trip drag)
/// - Committing a drag updates <see cref="CurveStretchState.CurrentCurve"/> and handle anchors
/// - Sliding purple triangles, +/- Handles uniform redistribution, and Tangent Off preserve exact current curve shape
/// - Supports Locked and Floating (interior handle re-parameterization with adaptive tangent magnitude) modes
/// </summary>
public static class CurveStretchSolver
{
    public const int MinHandles = 2;
    public const double MinHandleParamGap = 0.01;
    public const double MinTangentScale = 0.05;
    public const double MaxTangentScale = 5.0;

    private const double FirstOrderEnergyWeight = 0.01;
    private const double GoldenRatioConj = 0.6180339887498949;

    // 7-point Gauss-Legendre nodes and weights on [-1, 1] (exact for polynomials up to degree 13).
    private static readonly double[] GaussNodes =
    [
        -0.9491079123427585,
        -0.7415311855993945,
        -0.4058451513773972,
         0.0,
         0.4058451513773972,
         0.7415311855993945,
         0.9491079123427585
    ];

    private static readonly double[] GaussWeights =
    [
        0.1294849661688697,
        0.2797053914892766,
        0.3818300505051189,
        0.4179591836734694,
        0.3818300505051189,
        0.2797053914892766,
        0.1294849661688697
    ];

    /// <summary>
    /// Creates a deep immutable clone of a <see cref="BSplineCurveData"/> instance.
    /// </summary>
    public static BSplineCurveData CloneCurve(BSplineCurveData src)
    {
        ArgumentNullException.ThrowIfNull(src);
        return new BSplineCurveData
        {
            Degree = src.Degree,
            Knots = (double[])src.Knots.Clone(),
            ControlPoints = (Vec3[])src.ControlPoints.Clone(),
            Weights = src.Weights is not null ? (double[])src.Weights.Clone() : null
        };
    }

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

        AssembleAllOrderEnergyMatrices(
            originalCurve,
            tMin,
            span,
            out double[,] floatingEnergy,
            out double energyScale,
            out double[][,] orderEnergies);

        return new CurveStretchPreparedCurve
        {
            OriginalCurve = CloneCurve(originalCurve),
            DomainMin = tMin,
            DomainMax = tMax,
            DomainSpan = span,
            ArcLength = arcLength,
            CharacteristicLength = charLen,
            EnergyMatrix = floatingEnergy,
            EnergyScale = energyScale,
            OrderEnergyMatrices = orderEnergies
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

        var liveCurve = CloneCurve(prepared.OriginalCurve);
        var handles = RedistributeHandlesUniformly(prepared, liveCurve, MinHandles, 1, out int nextId);

        return new CurveStretchState
        {
            ParameterMode = parameterMode,
            ActiveHandleIndex = 0,
            Handles = handles,
            NextHandleId = nextId,
            CurrentCurve = liveCurve
        };
    }

    /// <summary>
    /// Increases handle count by 1 (up to Degree + 1) and uniformly redistributes all handles along
    /// <see cref="CurveStretchState.CurrentCurve"/> at u_k = k / (m - 1) with zero curve shape change,
    /// clearing stale tangent locks.
    /// </summary>
    public static bool TryAddHandle(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        out CurveStretchState nextState)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);

        nextState = state;
        if (state.Handles.Count >= prepared.MaxHandles || state.Handles.Count < MinHandles)
            return false;

        var baseCurve = CloneCurve(state.CurrentCurve ?? prepared.OriginalCurve);
        int newCount = state.Handles.Count + 1;
        var handles = RedistributeHandlesUniformly(prepared, baseCurve, newCount, state.NextHandleId, out int nextId);

        nextState = state with
        {
            Handles = handles,
            ActiveHandleIndex = newCount / 2,
            NextHandleId = nextId,
            CurrentCurve = baseCurve
        };
        return true;
    }

    /// <summary>
    /// Decreases handle count by 1 (down to 2) and uniformly redistributes all remaining handles along
    /// <see cref="CurveStretchState.CurrentCurve"/> at u_k = k / (m - 1) with zero curve shape change,
    /// clearing stale tangent locks.
    /// </summary>
    public static bool TryRemoveHandle(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        out CurveStretchState nextState)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);

        nextState = state;
        if (state.Handles.Count <= MinHandles)
            return false;

        var baseCurve = CloneCurve(state.CurrentCurve ?? prepared.OriginalCurve);
        int newCount = state.Handles.Count - 1;
        var handles = RedistributeHandlesUniformly(prepared, baseCurve, newCount, state.NextHandleId, out int nextId);

        nextState = state with
        {
            Handles = handles,
            ActiveHandleIndex = System.Math.Clamp(state.ActiveHandleIndex, 0, newCount - 1),
            NextHandleId = nextId,
            CurrentCurve = baseCurve
        };
        return true;
    }

    /// <summary>
    /// Toggles per-handle tangent locking on <paramref name="handleIndex"/>.
    /// Enabling samples the exact derivative from <see cref="CurveStretchState.CurrentCurve"/> (zero jump);
    /// disabling releases the tangent lock while keeping <see cref="CurveStretchState.CurrentCurve"/> 100% unchanged.
    /// </summary>
    public static CurveStretchState SetHandleTangentEnabled(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        int handleIndex,
        bool enabled)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);

        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;

        var h = state.Handles[handleIndex];
        if (h.TangentEnabled == enabled)
            return state;

        var baseCurve = state.CurrentCurve ?? prepared.OriginalCurve;
        CurveStretchHandle updated;
        if (enabled)
        {
            prepared.EvaluateCurveNormalized(baseCurve, h.Parameter, out _, out Vec3 tan);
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
    /// Slides a handle along <see cref="CurveStretchState.CurrentCurve"/> (purple triangle manipulator),
    /// strictly preserving handle ordering and re-anchoring position and tangent without modifying any CV.
    /// </summary>
    public static CurveStretchState SlideHandleParameter(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        int handleIndex,
        double targetNormalizedU,
        BSplineCurveData? referenceCurve = null)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);

        if (handleIndex < 0 || handleIndex >= state.Handles.Count)
            return state;

        var baseCurve = referenceCurve ?? state.CurrentCurve ?? prepared.OriginalCurve;
        (double minU, double maxU) = GetValidParameterBounds(state.Handles, handleIndex);
        double clampedU = System.Math.Clamp(targetNormalizedU, minU, maxU);

        prepared.EvaluateCurveNormalized(baseCurve, clampedU, out Vec3 pos, out Vec3 tan);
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
    /// Commits a solved curve onto <paramref name="state"/> after an interactive drag or discrete edit finishes,
    /// updating <see cref="CurveStretchState.CurrentCurve"/>, floating interior parameters, and handle anchors.
    /// </summary>
    public static CurveStretchState CommitSolvedCurve(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        CurveStretchSolveResult solved)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(state);
        ArgumentNullException.ThrowIfNull(solved);

        if (!solved.Success || solved.Curve is null)
            return state;

        var newCurve = CloneCurve(solved.Curve);
        int m = state.Handles.Count;
        var updatedHandles = new CurveStretchHandle[m];

        for (int k = 0; k < m; k++)
        {
            var h = state.Handles[k];
            double param = (k > 0 && k < m - 1 && k < solved.EffectiveParameters.Length)
                ? solved.EffectiveParameters[k]
                : h.Parameter;

            Vec3 pos = k < solved.EvaluatedPositions.Length
                ? solved.EvaluatedPositions[k]
                : h.Position;

            Vec3 tan = k < solved.EvaluatedTangents.Length && solved.EvaluatedTangents[k].Length > 1e-9
                ? solved.EvaluatedTangents[k]
                : h.TangentVector;

            double baseLen = h.TangentEnabled
                ? (h.BaseTangentLength > 1e-12 ? h.BaseTangentLength : tan.Length)
                : (tan.Length > 1e-9 ? tan.Length : prepared.CharacteristicLength);

            updatedHandles[k] = h with
            {
                Parameter = param,
                Position = pos,
                TangentVector = tan,
                BaseTangentLength = baseLen
            };
        }

        return state with
        {
            CurrentCurve = newCurve,
            Handles = updatedHandles
        };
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
    /// Convenience overload solving incrementally relative to <see cref="CurveStretchState.CurrentCurve"/>
    /// (falling back to <see cref="CurveStretchPreparedCurve.OriginalCurve"/> when null).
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

        return Solve(
            prepared,
            state.CurrentCurve ?? prepared.OriginalCurve,
            state,
            priorityHandleIndex,
            priorityIsTangent,
            curvatureCombSamples);
    }

    /// <summary>
    /// Solves the stretched curve incrementally relative to <paramref name="baseCurve"/> for the given <paramref name="state"/>.
    /// Diagnostics (<see cref="CurveStretchSolveResult.MaxCurveDeviation"/>, <see cref="CurveStretchSolveResult.MaxCvDisplacement"/>,
    /// <see cref="CurveStretchSolveResult.WasModified"/>) are always measured against <see cref="CurveStretchPreparedCurve.OriginalCurve"/>.
    /// </summary>
    public static CurveStretchSolveResult Solve(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData baseCurve,
        CurveStretchState state,
        int priorityHandleIndex = -1,
        bool priorityIsTangent = false,
        int curvatureCombSamples = 0)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(baseCurve);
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

        // Fast zero-delta check: when all handles already match baseCurve (e.g. purple triangle slide,
        // +/- Handles redistribution, Tangent On/Off, Undo/Redo), emit baseCurve with zero drift.
        if (IsZeroDeltaRelativeToBase(prepared, baseCurve, state.Handles, effectiveParams, out int zeroConstraintCount))
        {
            var unchanged = CloneCurve(baseCurve);
            return BuildResultFromCurve(
                prepared,
                state,
                unchanged,
                effectiveParams,
                isOverConstrained: zeroConstraintCount > prepared.ControlPointCount,
                constraintCount: zeroConstraintCount,
                deformationEnergy: 0.0,
                curvatureCombSamples: curvatureCombSamples);
        }

        bool adaptFloatingTan = state.ParameterMode == CurveStretchParameterMode.Floating && !priorityIsTangent;

        // In Floating mode, optimize interior handle parameters (1 .. m-2) on baseCurve to minimize deformation energy.
        // First (0) and last (m-1) handles always remain locked per Autodesk Alias specification.
        if (state.ParameterMode == CurveStretchParameterMode.Floating && m > 2)
        {
            OptimizeFloatingInteriorParameters(prepared, baseCurve, state, effectiveParams, activeIdx, priorityIsTangent, adaptFloatingTan);
        }

        if (!TrySolveForParameters(
                prepared,
                baseCurve,
                state.Handles,
                effectiveParams,
                activeIdx,
                priorityIsTangent,
                adaptFloatingTan,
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
        var baseCps = baseCurve.ControlPoints;
        var newCps = new Vec3[n];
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

            newCps[i] = baseCps[i] + d;
        }

        var resultCurve = new BSplineCurveData
        {
            Degree = baseCurve.Degree,
            Knots = (double[])baseCurve.Knots.Clone(),
            ControlPoints = newCps,
            Weights = baseCurve.Weights is not null
                ? (double[])baseCurve.Weights.Clone()
                : null
        };

        return BuildResultFromCurve(
            prepared,
            state,
            resultCurve,
            effectiveParams,
            isOverConstrained,
            constraintCount,
            energy,
            curvatureCombSamples);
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

    private static CurveStretchHandle[] RedistributeHandlesUniformly(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData baseCurve,
        int count,
        int startHandleId,
        out int nextHandleId)
    {
        var handles = new CurveStretchHandle[count];
        int id = startHandleId;

        for (int k = 0; k < count; k++)
        {
            double u = count > 1 ? (double)k / (count - 1) : 0.0;
            prepared.EvaluateCurveNormalized(baseCurve, u, out Vec3 pos, out Vec3 tan);
            double baseLen = tan.Length > 1e-9 ? tan.Length : prepared.CharacteristicLength;

            handles[k] = new CurveStretchHandle
            {
                Id = id++,
                Parameter = u,
                Position = pos,
                TangentEnabled = false,
                TangentVector = tan.Length > 1e-9 ? tan : Vec3.XAxis * baseLen,
                BaseTangentLength = baseLen
            };
        }

        nextHandleId = id;
        return handles;
    }

    private static bool IsZeroDeltaRelativeToBase(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData baseCurve,
        IReadOnlyList<CurveStretchHandle> handles,
        double[] parameters,
        out int constraintCount)
    {
        constraintCount = 0;
        double maxDelta = 0.0;

        for (int k = 0; k < handles.Count; k++)
        {
            prepared.EvaluateCurveNormalized(baseCurve, parameters[k], out Vec3 pBase, out Vec3 d1Base);
            double dp = Vec3.Distance(handles[k].Position, pBase);
            if (dp > maxDelta)
                maxDelta = dp;
            constraintCount++;

            if (handles[k].TangentEnabled)
            {
                double dt = Vec3.Distance(handles[k].TangentVector, d1Base);
                if (dt > maxDelta)
                    maxDelta = dt;
                constraintCount++;
            }
        }

        return maxDelta <= 1e-12;
    }

    private static CurveStretchSolveResult BuildResultFromCurve(
        CurveStretchPreparedCurve prepared,
        CurveStretchState state,
        BSplineCurveData resultCurve,
        double[] effectiveParams,
        bool isOverConstrained,
        int constraintCount,
        double deformationEnergy,
        int curvatureCombSamples)
    {
        int m = state.Handles.Count;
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

        int n = prepared.ControlPointCount;
        double maxCvDispFromOriginal = 0.0;
        for (int i = 0; i < n; i++)
        {
            double len = Vec3.Distance(resultCurve.ControlPoints[i], prepared.OriginalCurve.ControlPoints[i]);
            if (len > maxCvDispFromOriginal)
                maxCvDispFromOriginal = len;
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
            MaxCvDisplacement = maxCvDispFromOriginal,
            WasModified = maxCvDispFromOriginal > 1e-9,
            DeformationEnergy = deformationEnergy,
            CurvatureComb = comb
        };
    }

    /// <summary>
    /// Optimizes interior handle parameters u_1 .. u_{m-2} in Floating mode via bounded coarse-bracket +
    /// golden-section coordinate descent on <paramref name="baseCurve"/> to minimize variational deformation energy.
    /// </summary>
    private static void OptimizeFloatingInteriorParameters(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData baseCurve,
        CurveStretchState state,
        double[] parameters,
        int priorityHandleIndex,
        bool priorityIsTangent,
        bool adaptFloatingTangentMag)
    {
        int m = parameters.Length;
        double gap = System.Math.Min(MinHandleParamGap, 0.25 / System.Math.Max(m, 2));

        double EvalObjective(double[] candidateParams)
        {
            if (!TrySolveForParameters(
                    prepared,
                    baseCurve,
                    state.Handles,
                    candidateParams,
                    priorityHandleIndex,
                    priorityIsTangent,
                    adaptFloatingTangentMag,
                    out _,
                    out double energy,
                    out _,
                    out _))
            {
                return double.PositiveInfinity;
            }

            return energy;
        }

        const int maxSweeps = 2;
        const int coarseSamples = 15;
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

                // Seed 1: closest point on baseCurve to handle target position.
                double closestU = FindClosestCurveParamInInterval(prepared, baseCurve, state.Handles[k].Position, lo, hi);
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
                    bestU = refinedU;

                maxMove = System.Math.Max(maxMove, System.Math.Abs(bestU - currentU));
                parameters[k] = bestU;
            }

            if (maxMove < 1e-5)
                break;
        }
    }

    private static double FindClosestCurveParamInInterval(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData curve,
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
            prepared.EvaluateCurveNormalized(curve, u, out Vec3 p, out _);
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
    /// Core translation-invariant variational solver relative to <paramref name="baseCurve"/>:
    /// - Exact KKT saddle-point solve when r &lt;= n and constraints are linearly independent.
    /// - Automatic weighted damped least-squares fallback when over-constrained (r &gt; n) or near-singular.
    /// </summary>
    private static bool TrySolveForParameters(
        CurveStretchPreparedCurve prepared,
        BSplineCurveData baseCurve,
        IReadOnlyList<CurveStretchHandle> handles,
        double[] parameters,
        int priorityHandleIndex,
        bool priorityIsTangent,
        bool adaptFloatingTangentMag,
        out Vec3[] deltaCps,
        out double deformationEnergy,
        out bool isOverConstrained,
        out int constraintCount)
    {
        int n = prepared.ControlPointCount;
        int m = handles.Count;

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
            prepared.EvaluateCurveNormalized(baseCurve, u, out Vec3 pBase, out Vec3 d1Base);

            Vec3 dp = handles[k].Position - pBase;
            meanPosDelta += dp;

            for (int i = 0; i < n; i++)
                aMat[row, i] = r0[i];
            dq[row] = dp;
            isPositionRow[row] = true;
            weights[row] = (k == priorityHandleIndex && !priorityIsTangent) ? 100.0 : 10.0;
            row++;

            if (needTan)
            {
                Vec3 targetTan = handles[k].TangentVector;
                if (adaptFloatingTangentMag && k > 0 && k < m - 1 &&
                    targetTan.TryUnitize(out Vec3 unitTargetTan) &&
                    d1Base.Length > 1e-9)
                {
                    targetTan = unitTargetTan * (handles[k].TangentScale * d1Base.Length);
                }

                for (int i = 0; i < n; i++)
                    aMat[row, i] = r1[i];
                dq[row] = targetTan - d1Base;
                isPositionRow[row] = false;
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

        // Order-adaptive degree-minimizing shape energy E_{>= min(r, p)}:
        // Eliminates spurious higher-order curvature reversals and produces exact uniform CV acceleration
        // (e.g., exact degree-1 for 2 handles, exact degree-2 parabola for 3 handles, exact degree-3 cubic for 4 constraints).
        double[,] shapeEnergy = BuildShapeEnergyMatrix(prepared, r, includeLowerOrderTieBreaker: false, out double shapeScale);

        if (!isOverConstrained)
        {
            shiftedDelta = TrySolveExactKkt(shapeEnergy, aMat, shiftedDq, n, r);
            if (shiftedDelta is null)
            {
                // Multi-span curves with reduced interior knot continuity (C0/C1) may have dim(ker(E_{>=q})) > r;
                // retry exact KKT with a tiny lower-order fairing tie-breaker before degrading to weighted best-fit.
                double[,] regShapeEnergy = BuildShapeEnergyMatrix(prepared, r, includeLowerOrderTieBreaker: true, out shapeScale);
                shiftedDelta = TrySolveExactKkt(regShapeEnergy, aMat, shiftedDq, n, r);
                if (shiftedDelta is not null)
                    shapeEnergy = regShapeEnergy;
                else
                    isOverConstrained = true;
            }
        }

        if (shiftedDelta is null)
        {
            double[,] regShapeEnergy = BuildShapeEnergyMatrix(prepared, r, includeLowerOrderTieBreaker: true, out shapeScale);
            shiftedDelta = TrySolveWeightedLeastSquares(
                regShapeEnergy,
                shapeScale,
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

        // Evaluate actual geometric bending + stretching energy (E_2 + 0.01 E_1) as the Floating parameter objective
        // so Floating mode has a sharp, convex minimum that eliminates tangential CV bunching.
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

    private static double[,] BuildShapeEnergyMatrix(
        CurveStretchPreparedCurve prepared,
        int constraintCount,
        bool includeLowerOrderTieBreaker,
        out double scale)
    {
        int n = prepared.ControlPointCount;
        int deg = prepared.Degree;
        int q = System.Math.Clamp(constraintCount, 1, deg);

        var mat = new double[n, n];
        int termCount = 0;
        for (int k = q; k <= deg; k++)
        {
            var ek = prepared.OrderEnergyMatrices[k];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                    mat[i, j] += ek[i, j];
            }
            termCount++;
        }

        if (includeLowerOrderTieBreaker && q > 1)
        {
            // Tiny lower-order tie-breaker keeps C0/C1 multi-span curves SPD without distorting smooth polynomial spans.
            double wLow = 1e-5;
            var ePrev = prepared.OrderEnergyMatrices[q - 1];
            var e1 = prepared.OrderEnergyMatrices[1];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                    mat[i, j] += wLow * (ePrev[i, j] + 0.01 * e1[i, j]);
            }
        }

        scale = System.Math.Max(termCount, 1.0);
        return mat;
    }

    private static void AssembleAllOrderEnergyMatrices(
        BSplineCurveData curve,
        double tMin,
        double domainSpan,
        out double[,] floatingEnergy,
        out double floatingEnergyScale,
        out double[][,] orderEnergies)
    {
        int deg = curve.Degree;
        int n = curve.Count;
        double[] knots = curve.Knots;

        var rawOrders = new double[deg + 1][,];
        for (int k = 1; k <= deg; k++)
            rawOrders[k] = new double[n, n];

        var tmpPrepared = new CurveStretchPreparedCurve
        {
            OriginalCurve = curve,
            DomainMin = tMin,
            DomainMax = tMin + domainSpan,
            DomainSpan = domainSpan,
            ArcLength = 1.0,
            CharacteristicLength = 1.0,
            EnergyMatrix = rawOrders[1],
            EnergyScale = 1.0,
            OrderEnergyMatrices = rawOrders
        };

        // Precompute binomial coefficients up to deg for exact rational Leibniz derivatives.
        var binom = BuildBinomialTable(deg);
        var rDers = new double[deg + 1, n];
        int subIntervals = deg > 6 ? 2 : 1;

        for (int spanIdx = deg; spanIdx < n; spanIdx++)
        {
            double aSpan = (knots[spanIdx] - tMin) / domainSpan;
            double bSpan = (knots[spanIdx + 1] - tMin) / domainSpan;
            double hSpan = bSpan - aSpan;
            if (hSpan <= 1e-13)
                continue;

            int iStart = System.Math.Max(0, spanIdx - deg);
            int iEnd = System.Math.Min(n - 1, spanIdx);

            for (int sub = 0; sub < subIntervals; sub++)
            {
                double a = aSpan + hSpan * sub / subIntervals;
                double b = aSpan + hSpan * (sub + 1) / subIntervals;
                double halfH = 0.5 * (b - a);
                double mid = 0.5 * (a + b);

                for (int g = 0; g < GaussNodes.Length; g++)
                {
                    double u = mid + halfH * GaussNodes[g];
                    double w = halfH * GaussWeights[g];

                    EvaluateRationalBasisAllOrders(tmpPrepared, u, deg, binom, rDers);

                    for (int k = 1; k <= deg; k++)
                    {
                        var ek = rawOrders[k];
                        for (int i = iStart; i <= iEnd; i++)
                        {
                            double dki = rDers[k, i];
                            for (int j = i; j <= iEnd; j++)
                                ek[i, j] += w * (dki * rDers[k, j]);
                        }
                    }
                }
            }
        }

        // Symmetrize raw matrices, build geometric floating energy (E_2 + 0.01 E_1 or E_1 for deg 1),
        // and produce unit-trace-normalized order matrices so all orders k = q..p have O(1) conditioning.
        floatingEnergy = new double[n, n];
        orderEnergies = new double[deg + 1][,];
        orderEnergies[0] = new double[0, 0];

        for (int k = 1; k <= deg; k++)
        {
            var raw = rawOrders[k];
            double trace = 0.0;
            for (int i = 0; i < n; i++)
            {
                trace += raw[i, i];
                for (int j = i + 1; j < n; j++)
                    raw[j, i] = raw[i, j];
            }

            double normFactor = trace > 1e-14 ? (n / trace) : 1.0;
            var normalized = new double[n, n];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                    normalized[i, j] = raw[i, j] * normFactor;
            }
            orderEnergies[k] = normalized;
        }

        double floatTrace = 0.0;
        bool useSecond = deg >= 2;
        var raw1 = rawOrders[1];
        var raw2 = useSecond ? rawOrders[2] : rawOrders[1];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                floatingEnergy[i, j] = useSecond
                    ? (raw2[i, j] + FirstOrderEnergyWeight * raw1[i, j])
                    : raw1[i, j];
            }
            floatTrace += floatingEnergy[i, i];
        }

        floatingEnergyScale = System.Math.Max(floatTrace / System.Math.Max(n, 1), 1e-6);
    }

    private static double[,] BuildBinomialTable(int maxDeg)
    {
        var c = new double[maxDeg + 1, maxDeg + 1];
        for (int i = 0; i <= maxDeg; i++)
        {
            c[i, 0] = 1.0;
            c[i, i] = 1.0;
            for (int j = 1; j < i; j++)
                c[i, j] = c[i - 1, j - 1] + c[i - 1, j];
        }
        return c;
    }

    /// <summary>
    /// Evaluates exact rational (or polynomial) basis functions and all normalized derivatives k = 0 .. maxDeriv
    /// using the exact Leibniz quotient recurrence: R_i^(k) = (w_i N_i^(k) - sum_{m=1..k} C(k,m) W^(m) R_i^(k-m)) / W.
    /// </summary>
    private static void EvaluateRationalBasisAllOrders(
        CurveStretchPreparedCurve prepared,
        double normalizedU,
        int maxDeriv,
        double[,] binom,
        double[,] rDers)
    {
        var curve = prepared.OriginalCurve;
        int deg = curve.Degree;
        int n = curve.Count;
        double[] knots = curve.Knots;

        Array.Clear(rDers, 0, rDers.Length);

        double t = prepared.ToDomainParameter(normalizedU);
        int span = BSplineBasis.FindSpan(n, deg, knots, t);
        int stride = deg + 1;
        int bufLen = (maxDeriv + 1) * stride;
        Span<double> ders = bufLen <= 256 ? stackalloc double[bufLen] : new double[bufLen];
        BSplineBasis.EvaluateBasisDerivativesInto(span, t, deg, knots, maxDeriv, ders);

        int start = span - deg;
        Span<double> scalePow = stackalloc double[maxDeriv + 1];
        scalePow[0] = 1.0;
        for (int k = 1; k <= maxDeriv; k++)
            scalePow[k] = scalePow[k - 1] * prepared.DomainSpan;

        if (!curve.IsRational || curve.Weights is null)
        {
            for (int k = 0; k <= maxDeriv; k++)
            {
                double sk = scalePow[k];
                int rowOff = k * stride;
                for (int j = 0; j <= deg; j++)
                    rDers[k, start + j] = ders[rowOff + j] * sk;
            }
            return;
        }

        double[] weights = curve.Weights;
        Span<double> wDers = stackalloc double[maxDeriv + 1];
        for (int k = 0; k <= maxDeriv; k++)
        {
            double sk = scalePow[k];
            int rowOff = k * stride;
            double sum = 0.0;
            for (int j = 0; j <= deg; j++)
                sum += weights[start + j] * ders[rowOff + j] * sk;
            wDers[k] = sum;
        }

        double invW = System.Math.Abs(wDers[0]) > 1e-14 ? 1.0 / wDers[0] : 1.0;
        for (int j = 0; j <= deg; j++)
        {
            int idx = start + j;
            double wj = weights[idx];
            for (int k = 0; k <= maxDeriv; k++)
            {
                double val = wj * ders[k * stride + j] * scalePow[k];
                for (int m = 1; m <= k; m++)
                    val -= binom[k, m] * wDers[m] * rDers[k - m, idx];
                rDers[k, idx] = val * invW;
            }
        }
    }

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
}
