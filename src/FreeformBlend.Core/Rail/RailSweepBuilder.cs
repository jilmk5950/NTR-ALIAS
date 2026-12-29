using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;

namespace FreeformBlend.Core.Rail;

/// <summary>
/// Stage A kinematic sweep builder for Alias-style Rail surfaces.
/// Constructs a dense 3D swept surface grid S0(u, v) for all Phase 1 combinations
/// (1G1R, 2G1R, 1G2R, 2G2R) and projects it into a pure non-rational B-Spline control net.
/// Parameterization:
///   u in [0, 1] -> along Rail (0 = Gen 1, 1 = Gen 2 / rail end)
///   v in [0, 1] -> along Generation (0 = Rail 1, 1 = Rail 2 / gen end)
/// </summary>
internal static class RailSweepBuilder
{
    private readonly record struct OrthonormalFrame(Vec3 T, Vec3 U, Vec3 V);

    internal sealed class SweepGridCache
    {
        public required double[] UGrid { get; init; }
        public required double[] VGrid { get; init; }
        public required Vec3[,] GridPts { get; init; }
    }

    /// <summary>
    /// Builds the kinematic sweep prior control net of size (nU x nV) for the given target knot vectors.
    /// </summary>
    public static Vec3[,] BuildSweepPriorNet(
        RailBoundaryInput input,
        RailParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots,
        bool alignMonoToRailSurface = false)
    {
        int nU = uKnots.Length - uDeg - 1;
        int nV = vKnots.Length - vDeg - 1;
        int gridU = System.Math.Clamp(System.Math.Max(nU * 3 + 1, 25), 25, 97);
        int gridV = System.Math.Clamp(System.Math.Max(nV * 3 + 1, 25), 25, 97);

        var cache = BuildSweepGrid(input, parameters, alignMonoToRailSurface, gridU, gridV);
        return FitGridToControlNet(cache.GridPts, cache.UGrid, cache.VGrid, uDeg, uKnots, vDeg, vKnots);
    }

    /// <summary>
    /// Evaluates the dense 3D kinematic sweep grid once so Auto refinement can re-fit multiple knot vectors
    /// without repeating frame propagation and curve resampling.
    /// </summary>
    public static SweepGridCache BuildSweepGrid(
        RailBoundaryInput input,
        RailParameters parameters,
        bool alignMonoToRailSurface,
        int gridU = 49,
        int gridV = 49)
    {
        gridU = System.Math.Clamp(gridU, 25, 97);
        gridV = System.Math.Clamp(gridV, 25, 97);

        var uGrid = CreateUniformParams(gridU);
        var vGrid = CreateUniformParams(gridV);

        bool gen1Rebuild = parameters.Gen1.Rebuild;
        bool gen2Rebuild = parameters.HasGen2 && parameters.Gen2.Rebuild;
        bool rail1Rebuild = parameters.Rail1.Rebuild;
        bool rail2Rebuild = parameters.HasRail2 && parameters.Rail2.Rebuild;

        // In Bi-Rail Proportional mode, reparameterizing rebuilt rail(s) by uniform normalized arc-length
        // aligns spans proportionally along both rails.
        bool proportionalRails = parameters.IsBiRail && (rail1Rebuild || rail2Rebuild) &&
                                 parameters.BiSweepMode == BiRailSweepMode.Proportional;

        Vec3[] gen1Pts = SampleCurvePositions(input.Gen1, vGrid, useArcLength: gen1Rebuild);
        Vec3[]? gen2Pts = parameters.HasGen2 && input.Gen2 is not null
            ? SampleCurvePositions(input.Gen2, vGrid, useArcLength: gen2Rebuild)
            : null;
        Vec3[][] interiorGenPts = Array.Empty<Vec3[]>();
        if (input.InteriorGens is { Count: > 0 })
        {
            interiorGenPts = new Vec3[input.InteriorGens.Count][];
            for (int m = 0; m < input.InteriorGens.Count; m++)
                interiorGenPts[m] = SampleCurvePositions(input.InteriorGens[m], vGrid, useArcLength: parameters.RebuildInteriorGens);
        }

        bool rail1UseArc = rail1Rebuild || proportionalRails;
        Vec3[] rail1Pts = SampleCurvePositions(input.Rail1, uGrid, useArcLength: rail1UseArc);
        Vec3[]? rail2Pts = parameters.HasRail2 && input.Rail2 is not null
            ? SampleCurvePositions(input.Rail2, uGrid, useArcLength: rail2Rebuild || proportionalRails)
            : null;

        Vec3[,] gridPts = parameters.IsMonoRail
            ? BuildMonoRailGrid(input, parameters, uGrid, vGrid, gen1Pts, gen2Pts, interiorGenPts, rail1Pts, alignMonoToRailSurface, rail1UseArc)
            : BuildBiRailGrid(input, parameters, uGrid, vGrid, gen1Pts, gen2Pts, interiorGenPts, rail1Pts, rail2Pts!);

        return new SweepGridCache
        {
            UGrid = uGrid,
            VGrid = vGrid,
            GridPts = gridPts
        };
    }

    /// <summary>
    /// Smooth strictly-monotone cubic Bezier blend weight for Gen 2 along u in [0, 1].
    /// Alias Gen. Blend Value semantics:
    ///   0.5 -> equal influence at u = 0.5
    ///   -> 1.0 -> stronger Gen 1 influence (midpoint shifts toward u = 1)
    ///   -> 0.0 -> stronger Gen 2 influence (midpoint shifts toward u = 0)
    /// Uses 0 &lt; c1 &lt; c2 &lt; 1 everywhere so cubic+ B-Spline fits exhibit zero Runge overshoot at 0.0 / 1.0.
    /// </summary>
    public static double EvaluateGen2BlendWeight(double u, double genBlendValue)
    {
        u = System.Math.Clamp(u, 0.0, 1.0);
        double beta = System.Math.Clamp(genBlendValue, 0.0, 1.0);
        if (System.Math.Abs(beta - 0.5) < 1e-12)
            return u;

        double t = 1.0 - 2.0 * beta;
        double c1 = (1.0 / 3.0) + 0.36 * t + 0.08 * t * t;
        double c2 = (2.0 / 3.0) + 0.36 * t - 0.08 * t * t;
        double omu = 1.0 - u;
        return 3.0 * c1 * u * omu * omu + 3.0 * c2 * u * u * omu + u * u * u;
    }

    /// <summary>
    /// Resamples a Bi-Rail boundary onto uniform canonical <c>u</c> parameters by evaluating the original
    /// samples through a smooth strictly-monotone warp <c>s = tau(u)</c> mapping <c>canonicalU -> railU</c>.
    /// For a single interior section (k == 3), prefers an exact C-infinity quadratic Bezier warp when
    /// monotone (eliminating C1 PCHIP kinks on high-degree straight rails); otherwise uses Fritsch-Carlson PCHIP.
    /// </summary>
    public static EdgeBoundaryInput SynchronizeBiRailEdgeSamples(
        EdgeBoundaryInput railEdge,
        System.Collections.Generic.IReadOnlyList<double> canonicalU,
        System.Collections.Generic.IReadOnlyList<double> railU)
    {
        int k = canonicalU.Count;
        if (k < 3 || railU.Count != k || railEdge.Samples is not { Length: >= 2 })
            return railEdge;

        double maxDelta = 0.0;
        for (int i = 0; i < k; i++)
            maxDelta = System.Math.Max(maxDelta, System.Math.Abs(railU[i] - canonicalU[i]));
        if (maxDelta <= 1e-4)
            return railEdge;

        var x = new double[k];
        var y = new double[k];
        for (int i = 0; i < k; i++)
        {
            x[i] = System.Math.Clamp(canonicalU[i], 0.0, 1.0);
            y[i] = System.Math.Clamp(railU[i], 0.0, 1.0);
            if (i > 0 && (x[i] <= x[i - 1] + 1e-9 || y[i] <= y[i - 1] + 1e-9))
                return railEdge;
        }
        x[0] = 0.0; x[k - 1] = 1.0;
        y[0] = 0.0; y[k - 1] = 1.0;

        bool useQuadBezier = false;
        double quadC = 0.5;
        if (k == 3)
        {
            double denom = 2.0 * x[1] * (1.0 - x[1]);
            if (denom > 1e-9)
            {
                double c = (y[1] - x[1] * x[1]) / denom;
                if (c >= 0.05 && c <= 0.95)
                {
                    useQuadBezier = true;
                    quadC = c;
                }
            }
        }

        // Precompute Fritsch-Carlson monotone cubic Hermite slopes for fallback / k >= 4.
        double[]? h = null;
        double[]? m = null;
        if (!useQuadBezier)
        {
            h = new double[k - 1];
            var d = new double[k - 1];
            for (int i = 0; i < k - 1; i++)
            {
                h[i] = x[i + 1] - x[i];
                d[i] = (y[i + 1] - y[i]) / h[i];
            }

            m = new double[k];
            m[0] = ClampEndSlope(d[0], d[1], h[0], h[1]);
            m[k - 1] = ClampEndSlope(d[k - 2], d[k - 3], h[k - 2], h[k - 3]);
            for (int i = 1; i < k - 1; i++)
            {
                double w1 = 2.0 * h[i] + h[i - 1];
                double w2 = h[i] + 2.0 * h[i - 1];
                m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i]);
            }
        }

        double EvalTau(double u)
        {
            if (u <= 0.0) return 0.0;
            if (u >= 1.0) return 1.0;
            if (useQuadBezier)
                return System.Math.Clamp(2.0 * quadC * u * (1.0 - u) + u * u, 0.0, 1.0);

            int seg = 0;
            while (seg < k - 2 && x[seg + 1] < u)
                seg++;
            double hi = h![seg];
            double t = (u - x[seg]) / hi;
            double t2 = t * t;
            double t3 = t2 * t;
            double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
            double h10 = t3 - 2.0 * t2 + t;
            double h01 = -2.0 * t3 + 3.0 * t2;
            double h11 = t3 - t2;
            return System.Math.Clamp(h00 * y[seg] + h10 * hi * m![seg] + h01 * y[seg + 1] + h11 * hi * m[seg + 1], 0.0, 1.0);
        }

        EdgeSample[] src = railEdge.Samples;
        int n = src.Length;
        var resampled = new EdgeSample[n];
        int cursor = 0;

        for (int i = 0; i < n; i++)
        {
            double u = (double)i / (n - 1);
            if (i == 0)
            {
                resampled[i] = src[0] with { NormalizedU = 0.0 };
                continue;
            }
            if (i == n - 1)
            {
                resampled[i] = src[n - 1] with { NormalizedU = 1.0 };
                continue;
            }

            double s = EvalTau(u);
            while (cursor < n - 2 && src[cursor + 1].NormalizedU < s)
                cursor++;

            EdgeSample a = src[cursor];
            EdgeSample b = src[cursor + 1];
            double s0 = a.NormalizedU;
            double s1 = b.NormalizedU;
            double f = s1 > s0 + 1e-12 ? System.Math.Clamp((s - s0) / (s1 - s0), 0.0, 1.0) : 0.0;

            Vec3 pos = Vec3.Lerp(a.Position, b.Position, f);
            Vec3 eTan = Vec3.Lerp(a.EdgeTangent, b.EdgeTangent, f).UnitizeOrDefault(a.EdgeTangent);
            Vec3 cTan = Vec3.Lerp(a.CrossTangent, b.CrossTangent, f).UnitizeOrDefault(a.CrossTangent);
            Vec3 norm = Vec3.Lerp(a.SurfaceNormal, b.SurfaceNormal, f).UnitizeOrDefault(a.SurfaceNormal);
            bool hasSurf = a.HasSurface && b.HasSurface;
            Vec3? isoCross = a.IsoCrossDirection.HasValue && b.IsoCrossDirection.HasValue
                ? Vec3.Lerp(a.IsoCrossDirection.Value, b.IsoCrossDirection.Value, f).UnitizeOrDefault(a.IsoCrossDirection.Value)
                : (a.IsoCrossDirection ?? b.IsoCrossDirection);

            resampled[i] = new EdgeSample(
                NormalizedU: u,
                Position: pos,
                EdgeTangent: eTan,
                CrossTangent: cTan,
                SurfaceNormal: norm,
                KappaEE: a.KappaEE + (b.KappaEE - a.KappaEE) * f,
                KappaEC: a.KappaEC + (b.KappaEC - a.KappaEC) * f,
                KappaCC: a.KappaCC + (b.KappaCC - a.KappaCC) * f,
                HasSurface: hasSurf,
                CrossCurvatureRate: a.CrossCurvatureRate + (b.CrossCurvatureRate - a.CrossCurvatureRate) * f,
                IsoCrossDirection: isoCross);
        }

        return new EdgeBoundaryInput
        {
            Samples = resampled,
            UntrimmedStrip = null,
            ExactCurve = null,
            AdjacentStartTangent = railEdge.AdjacentStartTangent,
            AdjacentEndTangent = railEdge.AdjacentEndTangent
        };
    }

    private static double ClampEndSlope(double d0, double d1, double h0, double h1)
    {
        double s = ((2.0 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (s <= 0.0)
            return 0.0;
        if (s > 3.0 * d0)
            return 3.0 * d0;
        return s;
    }

    private static Vec3[,] InterpolateSectionProfiles(
        double[] sectionU,
        Vec3[][] profiles,
        double[] targetU)
    {
        int k = sectionU.Length;
        int nv = profiles[0].Length;
        int nu = targetU.Length;
        int p = System.Math.Min(3, k - 1);

        var knots = new double[k + p + 1];
        for (int i = 0; i <= p; i++)
            knots[i] = 0.0;
        for (int i = k; i <= k + p; i++)
            knots[i] = 1.0;
        for (int j = 1; j <= k - p - 1; j++)
        {
            double sum = 0.0;
            for (int r = j; r < j + p; r++)
                sum += sectionU[r];
            knots[j + p] = sum / p;
        }

        var mat = new double[k, k];
        var rhs = new double[k, nv * 3];
        Span<double> basis = stackalloc double[p + 1];

        for (int m = 0; m < k; m++)
        {
            double u = System.Math.Clamp(sectionU[m], 0.0, 1.0);
            int span = BSplineBasis.FindSpan(k, p, knots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, p, knots, 0, basis);
            int start = span - p;
            for (int r = 0; r <= p; r++)
                mat[m, start + r] += basis[r];

            Vec3[] prof = profiles[m];
            for (int j = 0; j < nv; j++)
            {
                rhs[m, j * 3] = prof[j].X;
                rhs[m, j * 3 + 1] = prof[j].Y;
                rhs[m, j * 3 + 2] = prof[j].Z;
            }
        }

        double[,] ctrl = DenseLinearSolver.SolveMultiRhs(mat, rhs);
        var result = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double u = System.Math.Clamp(targetU[i], 0.0, 1.0);
            int span = BSplineBasis.FindSpan(k, p, knots, u);
            BSplineBasis.EvaluateBasisDerivativesInto(span, u, p, knots, 0, basis);
            int start = span - p;

            for (int j = 0; j < nv; j++)
            {
                double x = 0.0, y = 0.0, z = 0.0;
                int colX = j * 3;
                for (int r = 0; r <= p; r++)
                {
                    double n = basis[r];
                    int row = start + r;
                    x += n * ctrl[row, colX];
                    y += n * ctrl[row, colX + 1];
                    z += n * ctrl[row, colX + 2];
                }
                result[i, j] = new Vec3(x, y, z);
            }
        }

        return result;
    }

    private static OrthonormalFrame EvaluateFrameAtU(OrthonormalFrame[] frames, double[] uGrid, double u)
    {
        int n = frames.Length;
        u = System.Math.Clamp(u, 0.0, 1.0);
        if (n == 1 || u <= 0.0)
            return frames[0];
        if (u >= 1.0)
            return frames[n - 1];

        int idx = 0;
        while (idx < n - 2 && uGrid[idx + 1] < u)
            idx++;

        double u0 = uGrid[idx];
        double u1 = uGrid[idx + 1];
        double frac = u1 > u0 + 1e-12 ? System.Math.Clamp((u - u0) / (u1 - u0), 0.0, 1.0) : 0.0;

        Vec3 t = Vec3.Lerp(frames[idx].T, frames[idx + 1].T, frac).UnitizeOrDefault(frames[idx].T);
        Vec3 vCand = Vec3.Lerp(frames[idx].V, frames[idx + 1].V, frac).ProjectOntoPlane(t);
        Vec3 v = vCand.UnitizeOrDefault(BuildPerpendicular(t));
        Vec3 uAxis = Vec3.Cross(v, t).UnitizeOrDefault(BuildPerpendicular(t));
        return new OrthonormalFrame(t, uAxis, v);
    }

    /// <summary>
    /// Transports a 1-Gen Mono-Rail generation curve along the full rail from <paramref name="fromU"/> to
    /// <paramref name="toU"/> using double-reflection RMF (Natural) or pure translation (Parallel),
    /// updating <paramref name="pivot"/> identically so sub-range sweeping stays anchored cleanly.
    /// </summary>
    public static EdgeBoundaryInput TransportMonoGenAlongRail(
        EdgeBoundaryInput gen1,
        EdgeBoundaryInput fullRail1,
        double fromU,
        double toU,
        MonoRailSweepMode mode,
        ref Vec3 pivot)
    {
        double f0 = System.Math.Clamp(fromU, 0.0, 1.0);
        double f1 = System.Math.Clamp(toU, 0.0, 1.0);
        if (System.Math.Abs(f1 - f0) <= 1e-5 || gen1.Samples is not { Length: >= 2 } || fullRail1.Samples is not { Length: >= 2 })
            return gen1;

        const int railSamples = 65;
        var uGrid = CreateUniformParams(railSamples);
        Vec3[] railPts = SampleCurvePositions(fullRail1, uGrid, useArcLength: false);
        Vec3[] railTans = ComputePolylineUnitTangents(railPts);
        OrthonormalFrame[] frames = BuildRmfFrames(railPts, railTans, anchorIndex: 0);

        Vec3 pFrom = EvaluatePolylineAtFrac(railPts, f0);
        Vec3 pTo = EvaluatePolylineAtFrac(railPts, f1);
        OrthonormalFrame frameFrom = EvaluateFrameAtU(frames, uGrid, f0);
        OrthonormalFrame frameTo = EvaluateFrameAtU(frames, uGrid, f1);

        Vec3 TransformPoint(Vec3 p) => mode == MonoRailSweepMode.Parallel
            ? p + (pTo - pFrom)
            : pTo + TransformFrameVector(p - pFrom, frameFrom, frameTo);

        Vec3 TransformDir(Vec3 v) => mode == MonoRailSweepMode.Parallel
            ? v
            : TransformFrameVector(v, frameFrom, frameTo).UnitizeOrDefault(v);

        pivot = TransformPoint(pivot);

        var moved = new EdgeSample[gen1.Samples.Length];
        for (int i = 0; i < gen1.Samples.Length; i++)
        {
            var s = gen1.Samples[i];
            moved[i] = s with
            {
                Position = TransformPoint(s.Position),
                EdgeTangent = TransformDir(s.EdgeTangent),
                CrossTangent = s.HasSurface ? TransformDir(s.CrossTangent) : s.CrossTangent,
                SurfaceNormal = s.HasSurface ? TransformDir(s.SurfaceNormal) : s.SurfaceNormal
            };
        }

        return new EdgeBoundaryInput
        {
            Samples = moved,
            UntrimmedStrip = null,
            ExactCurve = null,
            AdjacentStartTangent = gen1.AdjacentStartTangent,
            AdjacentEndTangent = gen1.AdjacentEndTangent
        };
    }

    private static Vec3[,] BuildMonoRailGrid(
        RailBoundaryInput input,
        RailParameters parameters,
        double[] uGrid,
        double[] vGrid,
        Vec3[] gen1Pts,
        Vec3[]? gen2Pts,
        Vec3[][] interiorGenPts,
        Vec3[] rail1Pts,
        bool alignMonoToRailSurface,
        bool rail1UseArcLength)
    {
        int nu = uGrid.Length;
        int nv = vGrid.Length;

        // Determine attachment point on Gen 1 (at MonoCustomGen1Pivot or MonoGen1AttachV) and Rail 1 (at MonoRail1AttachU).
        Vec3 gen1AttachPt = input.MonoCustomGen1Pivot ?? EvaluatePolylineAtFrac(gen1Pts, input.MonoGen1AttachV);
        double attachU = parameters.HasGen2 ? 0.0 : System.Math.Clamp(input.MonoRail1AttachU, 0.0, 1.0);
        Vec3 railAttachPt = EvaluatePolylineAtFrac(rail1Pts, attachU);

        // Apply FixedCurve shift if Gen 1 and Rail 1 are separated in space.
        Vec3 railShift = Vec3.Zero;
        if (parameters.FixedCurve == RailFixedCurve.Gen)
            railShift = gen1AttachPt - railAttachPt;

        var effRail = new Vec3[nu];
        for (int i = 0; i < nu; i++)
            effRail[i] = rail1Pts[i] + railShift;

        int attachIdx = System.Math.Clamp((int)System.Math.Round(attachU * (nu - 1)), 0, nu - 1);
        Vec3[] railTangents = ComputePolylineUnitTangents(effRail);
        OrthonormalFrame[] frames = alignMonoToRailSurface
            ? BuildSurfaceDarbouxFrames(input.Rail1, uGrid, effRail, railTangents, rail1UseArcLength, attachIdx)
            : BuildRmfFrames(effRail, railTangents, anchorIndex: attachIdx);

        // Sweep Gen 1 from attachIdx across all u stations.
        var sweepA = new Vec3[nu, nv];
        OrthonormalFrame frame0 = frames[attachIdx];
        double rotTotalRad = !parameters.HasGen2
            ? parameters.RotateXformDeg * (System.Math.PI / 180.0)
            : 0.0;
        double scaleEnd = !parameters.HasGen2
            ? System.Math.Max(parameters.ScaleXform, 1e-4)
            : 1.0;

        for (int i = 0; i < nu; i++)
        {
            double du = uGrid[i] - attachU;
            double scale = System.Math.Max(1.0 + du * (scaleEnd - 1.0), 1e-4);
            double theta = du * rotTotalRad;

            Vec3 origin = effRail[i];
            Vec3 axis = railTangents[i];
            OrthonormalFrame fi = frames[i];

            for (int j = 0; j < nv; j++)
            {
                Vec3 offset = gen1Pts[j] - gen1AttachPt;
                Vec3 rotated = parameters.MonoSweepMode == MonoRailSweepMode.Parallel
                    ? offset
                    : TransformFrameVector(offset, frame0, fi);

                if (System.Math.Abs(theta) > 1e-12)
                    rotated = RotateAroundAxis(rotated, axis, theta);

                sweepA[i, j] = origin + rotated * scale;
            }
        }

        if (!parameters.HasGen2 || gen2Pts is null)
            return sweepA;

        // 2+ Multi-Gen Mono-Rail: interpolate all K sections smoothly in local sweep frames.
        if (interiorGenPts.Length > 0)
        {
            int kCount = interiorGenPts.Length + 2;
            var sectionU = new double[kCount];
            var profiles = new Vec3[kCount][];
            sectionU[0] = 0.0;
            sectionU[kCount - 1] = 1.0;

            for (int m = 0; m < kCount; m++)
            {
                Vec3[] secPts;
                double secAttachV;
                if (m == 0)
                {
                    secPts = gen1Pts;
                    secAttachV = input.MonoGen1AttachV;
                }
                else if (m == kCount - 1)
                {
                    secPts = gen2Pts;
                    secAttachV = input.MonoGen2AttachV;
                }
                else
                {
                    int im = m - 1;
                    sectionU[m] = input.InteriorGenU[im];
                    secPts = interiorGenPts[im];
                    secAttachV = im < input.InteriorGenMonoAttachV.Count ? input.InteriorGenMonoAttachV[im] : 0.0;
                }

                Vec3 attachPt = EvaluatePolylineAtFrac(secPts, secAttachV);
                OrthonormalFrame fSec = EvaluateFrameAtU(frames, uGrid, sectionU[m]);
                var local = new Vec3[nv];
                for (int j = 0; j < nv; j++)
                {
                    Vec3 off = secPts[j] - attachPt;
                    local[j] = parameters.MonoSweepMode == MonoRailSweepMode.Parallel
                        ? off
                        : new Vec3(Vec3.Dot(off, fSec.T), Vec3.Dot(off, fSec.U), Vec3.Dot(off, fSec.V));
                }
                profiles[m] = local;
            }

            Vec3[,] interpLocal = InterpolateSectionProfiles(sectionU, profiles, uGrid);
            var multiResult = new Vec3[nu, nv];
            for (int i = 0; i < nu; i++)
            {
                Vec3 origin = effRail[i];
                OrthonormalFrame fi = frames[i];
                for (int j = 0; j < nv; j++)
                {
                    Vec3 q = interpLocal[i, j];
                    Vec3 worldOff = parameters.MonoSweepMode == MonoRailSweepMode.Parallel
                        ? q
                        : fi.T * q.X + fi.U * q.Y + fi.V * q.Z;
                    multiResult[i, j] = origin + worldOff;
                }
            }
            return multiResult;
        }

        // 2-Gen Mono-Rail: also sweep Gen 2 backward from u = 1 (end of rail) and blend smoothly.
        Vec3 gen2AttachPt = EvaluatePolylineAtFrac(gen2Pts, input.MonoGen2AttachV);
        OrthonormalFrame frame1 = frames[nu - 1];

        var result = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double w2 = EvaluateGen2BlendWeight(uGrid[i], parameters.GenBlendValue);
            double w1 = 1.0 - w2;
            Vec3 origin = effRail[i];
            OrthonormalFrame fi = frames[i];

            for (int j = 0; j < nv; j++)
            {
                Vec3 offset2 = gen2Pts[j] - gen2AttachPt;
                Vec3 rot2 = parameters.MonoSweepMode == MonoRailSweepMode.Parallel
                    ? offset2
                    : TransformFrameVector(offset2, frame1, fi);
                Vec3 pB = origin + rot2;
                result[i, j] = sweepA[i, j] * w1 + pB * w2;
            }
        }

        return result;
    }

    private static Vec3[,] BuildBiRailGrid(
        RailBoundaryInput input,
        RailParameters parameters,
        double[] uGrid,
        double[] vGrid,
        Vec3[] gen1Pts,
        Vec3[]? gen2Pts,
        Vec3[][] interiorGenPts,
        Vec3[] rail1Pts,
        Vec3[] rail2Pts)
    {
        int nu = uGrid.Length;
        int nv = vGrid.Length;

        Vec3[] r1Tans = ComputePolylineUnitTangents(rail1Pts);
        Vec3[] r2Tans = ComputePolylineUnitTangents(rail2Pts);

        // Compute chord direction X(u) = unit(R2(u) - R1(u)) and twist-free local frames (X, Y, Z).
        var chords = new Vec3[nu];
        var chordLens = new double[nu];
        var avgTans = new Vec3[nu];

        for (int i = 0; i < nu; i++)
        {
            Vec3 d = rail2Pts[i] - rail1Pts[i];
            double len = d.Length;
            chordLens[i] = len;
            if (len > 1e-10)
                chords[i] = d / len;
            else if (i > 0)
                chords[i] = chords[i - 1];
            else
                chords[i] = Vec3.YAxis;

            Vec3 tAvg = r1Tans[i] + r2Tans[i];
            avgTans[i] = tAvg.UnitizeOrDefault(r1Tans[i]);
        }

        // Propagate chord-aligned minimal-rotation frames anchored at u = 0.
        OrthonormalFrame[] framesFromStart = BuildBiRailFrames(chords, avgTans, anchorIndex: 0);

        bool nonProp = parameters.TransformControl == BiRailTransformControl.NonPropScale;

        // 2+ Multi-Gen Bi-Rail: interpolate all K sections in chord-aligned local coordinates.
        if (interiorGenPts.Length > 0 && gen2Pts is not null)
        {
            int kCount = interiorGenPts.Length + 2;
            var sectionU = new double[kCount];
            var profiles = new Vec3[kCount][];
            sectionU[0] = 0.0;
            sectionU[kCount - 1] = 1.0;

            for (int m = 0; m < kCount; m++)
            {
                Vec3[] secPts;
                if (m == 0)
                    secPts = gen1Pts;
                else if (m == kCount - 1)
                    secPts = gen2Pts;
                else
                {
                    int im = m - 1;
                    sectionU[m] = input.InteriorGenU[im];
                    secPts = interiorGenPts[im];
                }

                Vec3 g0 = secPts[0];
                Vec3 g1 = secPts[nv - 1];
                Vec3 gChord = g1 - g0;
                double gLen = gChord.Length;
                var local = new Vec3[nv];

                if (gLen <= 1e-10)
                {
                    for (int j = 0; j < nv; j++)
                        local[j] = new Vec3((double)j / (nv - 1), 0.0, 0.0);
                }
                else
                {
                    Vec3 gDir = gChord / gLen;
                    OrthonormalFrame fSec = EvaluateFrameAtU(framesFromStart, uGrid, sectionU[m]);
                    Vec3 zRef = fSec.V.ProjectOntoPlane(gDir).UnitizeOrDefault(BuildPerpendicular(gDir));
                    Vec3 yRef = Vec3.Cross(zRef, gDir).UnitizeOrDefault(BuildPerpendicular(gDir));
                    double invTrans = nonProp ? 1.0 : 1.0 / gLen;

                    for (int j = 0; j < nv; j++)
                    {
                        Vec3 delta = secPts[j] - g0;
                        local[j] = new Vec3(
                            Vec3.Dot(delta, gDir) / gLen,
                            Vec3.Dot(delta, yRef) * invTrans,
                            Vec3.Dot(delta, zRef) * invTrans);
                    }
                    local[0] = new Vec3(0.0, 0.0, 0.0);
                    local[nv - 1] = new Vec3(1.0, 0.0, 0.0);
                }

                profiles[m] = local;
            }

            Vec3[,] interpLocal = InterpolateSectionProfiles(sectionU, profiles, uGrid);
            var multiGrid = new Vec3[nu, nv];
            for (int i = 0; i < nu; i++)
            {
                Vec3 r1 = rail1Pts[i];
                Vec3 r2 = rail2Pts[i];
                double len = chordLens[i];
                double transScale = nonProp ? 1.0 : len;
                OrthonormalFrame fi = framesFromStart[i];

                for (int j = 0; j < nv; j++)
                {
                    if (j == 0)
                        multiGrid[i, j] = r1;
                    else if (j == nv - 1)
                        multiGrid[i, j] = r2;
                    else
                    {
                        Vec3 q = interpLocal[i, j];
                        multiGrid[i, j] = r1 + fi.T * (len * q.X) + fi.U * (transScale * q.Y) + fi.V * (transScale * q.Z);
                    }
                }
            }
            return multiGrid;
        }

        Vec3[,] sweepA = SweepSingleGenAcrossBiRail(gen1Pts, rail1Pts, rail2Pts, chordLens, framesFromStart, anchorIdx: 0, nonProp);

        if (!parameters.HasGen2 || gen2Pts is null)
            return sweepA;

        // 2-Gen Bi-Rail: sweep Gen 2 backward from u = 1 using the same smooth frame field (anchored at u = nu - 1)
        // and blend with Alias Gen. Blend Value.
        OrthonormalFrame[] framesFromEnd = BuildBiRailFrames(chords, avgTans, anchorIndex: nu - 1);
        Vec3[,] sweepB = SweepSingleGenAcrossBiRail(gen2Pts, rail1Pts, rail2Pts, chordLens, framesFromEnd, anchorIdx: nu - 1, nonProp);

        var result = new Vec3[nu, nv];
        for (int i = 0; i < nu; i++)
        {
            double w2 = EvaluateGen2BlendWeight(uGrid[i], parameters.GenBlendValue);
            double w1 = 1.0 - w2;
            for (int j = 0; j < nv; j++)
                result[i, j] = sweepA[i, j] * w1 + sweepB[i, j] * w2;
        }

        return result;
    }

    private static Vec3[,] SweepSingleGenAcrossBiRail(
        Vec3[] genPts,
        Vec3[] rail1Pts,
        Vec3[] rail2Pts,
        double[] chordLens,
        OrthonormalFrame[] frames,
        int anchorIdx,
        bool nonProportional)
    {
        int nu = rail1Pts.Length;
        int nv = genPts.Length;
        var grid = new Vec3[nu, nv];

        Vec3 g0 = genPts[0];
        Vec3 g1 = genPts[nv - 1];
        Vec3 gChord = g1 - g0;
        double gLen = gChord.Length;

        if (gLen <= 1e-10)
        {
            // Degenerate zero-length generation curve: ruled surface between Rail 1 and Rail 2.
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < nv; j++)
                {
                    double t = (double)j / (nv - 1);
                    grid[i, j] = Vec3.Lerp(rail1Pts[i], rail2Pts[i], t);
                }
            }
            return grid;
        }

        // Align the reference frame at anchorIdx to the generation curve's actual chord direction
        // (eliminating any tiny corner gap tilt between Gen endpoints and Rail endpoints).
        Vec3 gDir = gChord / gLen;
        OrthonormalFrame fAnchor = frames[anchorIdx];
        Vec3 zRef = fAnchor.V.ProjectOntoPlane(gDir).UnitizeOrDefault(BuildPerpendicular(gDir));
        Vec3 yRef = Vec3.Cross(zRef, gDir).UnitizeOrDefault(BuildPerpendicular(gDir));
        var genRefFrame = new OrthonormalFrame(gDir, yRef, zRef);

        var xi = new double[nv];
        var eta = new double[nv];
        var zeta = new double[nv];

        for (int j = 0; j < nv; j++)
        {
            Vec3 delta = genPts[j] - g0;
            xi[j] = Vec3.Dot(delta, genRefFrame.T) / gLen;
            eta[j] = Vec3.Dot(delta, genRefFrame.U) / gLen;
            zeta[j] = Vec3.Dot(delta, genRefFrame.V) / gLen;
        }

        // Pin exact endpoints so v=0 sits strictly on Rail 1 and v=1 sits strictly on Rail 2.
        xi[0] = 0.0; eta[0] = 0.0; zeta[0] = 0.0;
        xi[nv - 1] = 1.0; eta[nv - 1] = 0.0; zeta[nv - 1] = 0.0;

        for (int i = 0; i < nu; i++)
        {
            Vec3 r1 = rail1Pts[i];
            Vec3 r2 = rail2Pts[i];
            double len = chordLens[i];
            OrthonormalFrame fi = frames[i];

            double transverseScale = nonProportional ? gLen : len;

            for (int j = 0; j < nv; j++)
            {
                if (j == 0)
                {
                    grid[i, j] = r1;
                }
                else if (j == nv - 1)
                {
                    grid[i, j] = r2;
                }
                else
                {
                    grid[i, j] = r1
                        + fi.T * (len * xi[j])
                        + fi.U * (transverseScale * eta[j])
                        + fi.V * (transverseScale * zeta[j]);
                }
            }
        }

        return grid;
    }

    /// <summary>
    /// Separable 2D pinned-end least-squares fit of a sampled 3D grid onto a tensor-product B-Spline net.
    /// Factorizes each axis's normal matrix once via Cholesky and back-substitutes across all rows/columns.
    /// </summary>
    internal static Vec3[,] FitGridToControlNet(
        Vec3[,] gridPts,
        double[] uGrid,
        double[] vGrid,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots)
    {
        int nu = uGrid.Length;
        int nv = vGrid.Length;
        int nU = uKnots.Length - uDeg - 1;
        int nV = vKnots.Length - vDeg - 1;

        double autoD3U = uDeg >= 6 ? 1e-7 : 0.0;
        double autoD3V = vDeg >= 6 ? 1e-7 : 0.0;

        // Pass 1: Fit each constant-v row along U with a single shared Cholesky factorization.
        var temp = new Vec3[nU, nv];
        var rowPts = new Vec3[nu];
        var uSolver = PinnedFitFactorization.Create(uGrid, uDeg, uKnots, autoD3U);

        for (int c = 0; c < nv; c++)
        {
            for (int r = 0; r < nu; r++)
                rowPts[r] = gridPts[r, c];

            Vec3[] fittedRow = uSolver.Solve(rowPts);
            for (int i = 0; i < nU; i++)
                temp[i, c] = fittedRow[i];
        }

        // Pass 2: Fit each U control column along V with a single shared Cholesky factorization.
        var cps = new Vec3[nU, nV];
        var colPts = new Vec3[nv];
        var vSolver = PinnedFitFactorization.Create(vGrid, vDeg, vKnots, autoD3V);

        for (int i = 0; i < nU; i++)
        {
            for (int c = 0; c < nv; c++)
                colPts[c] = temp[i, c];

            Vec3[] fittedCol = vSolver.Solve(colPts);
            for (int j = 0; j < nV; j++)
                cps[i, j] = fittedCol[j];
        }

        return cps;
    }

    private sealed class PinnedFitFactorization
    {
        private readonly double[] _parameters;
        private readonly int _degree;
        private readonly double[] _knots;
        private readonly int _nCtrl;
        private readonly int _freeCount;
        private readonly double _autoD3Weight;
        private readonly double[,]? _choleskyLower;
        private readonly double[,]? _ataFallback;
        private readonly int[] _iStarts;
        private readonly double[,] _basis;
        private readonly double[] _n0;
        private readonly double[] _nLast;
        private readonly double[] _d3StartCoeff;
        private readonly double[] _d3EndCoeff;

        private PinnedFitFactorization(
            double[] parameters,
            int degree,
            double[] knots,
            int nCtrl,
            double autoD3Weight,
            double[,]? choleskyLower,
            double[,]? ataFallback,
            int[] iStarts,
            double[,] basis,
            double[] n0,
            double[] nLast,
            double[] d3StartCoeff,
            double[] d3EndCoeff)
        {
            _parameters = parameters;
            _degree = degree;
            _knots = knots;
            _nCtrl = nCtrl;
            _freeCount = System.Math.Max(0, nCtrl - 2);
            _autoD3Weight = autoD3Weight;
            _choleskyLower = choleskyLower;
            _ataFallback = ataFallback;
            _iStarts = iStarts;
            _basis = basis;
            _n0 = n0;
            _nLast = nLast;
            _d3StartCoeff = d3StartCoeff;
            _d3EndCoeff = d3EndCoeff;
        }

        public static PinnedFitFactorization Create(double[] parameters, int degree, double[] knots, double autoD3Weight)
        {
            int nCtrl = knots.Length - degree - 1;
            int freeCount = nCtrl - 2;
            int sampleCount = parameters.Length;

            if (freeCount <= 0)
            {
                return new PinnedFitFactorization(
                    parameters, degree, knots, nCtrl, autoD3Weight,
                    null, null, Array.Empty<int>(), new double[0, 0],
                    Array.Empty<double>(), Array.Empty<double>(),
                    Array.Empty<double>(), Array.Empty<double>());
            }

            var iStarts = new int[sampleCount];
            var basis = new double[sampleCount, degree + 1];
            var n0 = new double[sampleCount];
            var nLast = new double[sampleCount];
            var ata = new double[freeCount, freeCount];
            var d3StartCoeff = new double[freeCount];
            var d3EndCoeff = new double[freeCount];

            int stride = degree + 1;
            Span<double> nBuf = stride <= 32 ? stackalloc double[stride] : new double[stride];

            for (int s = 0; s < sampleCount; s++)
            {
                double t = System.Math.Clamp(parameters[s], knots[degree], knots[nCtrl]);
                int span = BSplineBasis.FindSpan(nCtrl, degree, knots, t);
                BSplineBasis.EvaluateBasisDerivativesInto(span, t, degree, knots, 0, nBuf);
                int iStart = span - degree;
                iStarts[s] = iStart;

                for (int k = 0; k <= degree; k++)
                {
                    double nk = nBuf[k];
                    basis[s, k] = nk;
                    int idx = iStart + k;
                    if (idx == 0) n0[s] += nk;
                    else if (idx == nCtrl - 1) nLast[s] += nk;
                }

                for (int a = 0; a <= degree; a++)
                {
                    int idxA = iStart + a;
                    if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                    int row = idxA - 1;
                    double na = nBuf[a];
                    for (int b = 0; b <= degree; b++)
                    {
                        int idxB = iStart + b;
                        if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                        ata[row, idxB - 1] += na * nBuf[b];
                    }
                }
            }

            if (autoD3Weight > 0.0 && nCtrl >= 4)
            {
                double w3 = autoD3Weight * sampleCount;
                Span<double> c3 = stackalloc double[4] { 1.0, -3.0, 3.0, -1.0 };

                for (int i = 0; i <= nCtrl - 4; i++)
                {
                    double fixed0 = 0.0;
                    double fixedLast = 0.0;
                    for (int t = 0; t < 4; t++)
                    {
                        int idx = i + t;
                        if (idx == 0) fixed0 += c3[t];
                        else if (idx == nCtrl - 1) fixedLast += c3[t];
                    }

                    for (int ta = 0; ta < 4; ta++)
                    {
                        int idxA = i + ta;
                        if (idxA <= 0 || idxA >= nCtrl - 1) continue;
                        int row = idxA - 1;
                        double ca = c3[ta];
                        d3StartCoeff[row] -= w3 * ca * fixed0;
                        d3EndCoeff[row] -= w3 * ca * fixedLast;

                        for (int tb = 0; tb < 4; tb++)
                        {
                            int idxB = i + tb;
                            if (idxB <= 0 || idxB >= nCtrl - 1) continue;
                            ata[row, idxB - 1] += w3 * ca * c3[tb];
                        }
                    }
                }
            }

            for (int i = 0; i < freeCount; i++)
                ata[i, i] += 1e-12;

            bool ok = DenseLinearSolver.TryFactorizeCholesky(ata, out double[,] lower);
            return new PinnedFitFactorization(
                parameters, degree, knots, nCtrl, autoD3Weight,
                ok ? lower : null,
                ok ? null : ata,
                iStarts, basis, n0, nLast, d3StartCoeff, d3EndCoeff);
        }

        public Vec3[] Solve(Vec3[] targetPoints)
        {
            var ctrl = new Vec3[_nCtrl];
            ctrl[0] = targetPoints[0];
            ctrl[_nCtrl - 1] = targetPoints[^1];
            if (_freeCount <= 0)
                return ctrl;

            var rhsX = new double[_freeCount];
            var rhsY = new double[_freeCount];
            var rhsZ = new double[_freeCount];

            Vec3 p0 = ctrl[0];
            Vec3 pLast = ctrl[_nCtrl - 1];
            int sampleCount = _parameters.Length;

            for (int s = 0; s < sampleCount; s++)
            {
                Vec3 pt = targetPoints[s];
                double w0 = _n0[s];
                double wL = _nLast[s];
                double rx = pt.X - w0 * p0.X - wL * pLast.X;
                double ry = pt.Y - w0 * p0.Y - wL * pLast.Y;
                double rz = pt.Z - w0 * p0.Z - wL * pLast.Z;

                int iStart = _iStarts[s];
                for (int a = 0; a <= _degree; a++)
                {
                    int idxA = iStart + a;
                    if (idxA <= 0 || idxA >= _nCtrl - 1) continue;
                    int row = idxA - 1;
                    double na = _basis[s, a];
                    rhsX[row] += na * rx;
                    rhsY[row] += na * ry;
                    rhsZ[row] += na * rz;
                }
            }

            if (_autoD3Weight > 0.0 && _nCtrl >= 4)
            {
                for (int r = 0; r < _freeCount; r++)
                {
                    double cs = _d3StartCoeff[r];
                    double ce = _d3EndCoeff[r];
                    rhsX[r] += cs * p0.X + ce * pLast.X;
                    rhsY[r] += cs * p0.Y + ce * pLast.Y;
                    rhsZ[r] += cs * p0.Z + ce * pLast.Z;
                }
            }

            if (_choleskyLower is not null)
            {
                double[] x = DenseLinearSolver.SolveCholesky(_choleskyLower, rhsX);
                double[] y = DenseLinearSolver.SolveCholesky(_choleskyLower, rhsY);
                double[] z = DenseLinearSolver.SolveCholesky(_choleskyLower, rhsZ);
                for (int i = 0; i < _freeCount; i++)
                    ctrl[i + 1] = new Vec3(x[i], y[i], z[i]);
                return ctrl;
            }

            var atb = new double[_freeCount, 3];
            for (int i = 0; i < _freeCount; i++)
            {
                atb[i, 0] = rhsX[i];
                atb[i, 1] = rhsY[i];
                atb[i, 2] = rhsZ[i];
            }
            double[,] solved = DenseLinearSolver.SolveMultiRhs(_ataFallback!, atb);
            for (int i = 0; i < _freeCount; i++)
                ctrl[i + 1] = new Vec3(solved[i, 0], solved[i, 1], solved[i, 2]);
            return ctrl;
        }
    }

    /// <summary>
    /// Computes Darboux frames aligned with the Rail 1 support surface normal and cross-tangent,
    /// falling back smoothly to double-reflection RMF propagation whenever surface data is missing.
    /// </summary>
    private static OrthonormalFrame[] BuildSurfaceDarbouxFrames(
        EdgeBoundaryInput rail1,
        double[] uGrid,
        Vec3[] effRail,
        Vec3[] tangents,
        bool useArcLength,
        int anchorIndex)
    {
        int n = effRail.Length;
        var frames = new OrthonormalFrame[n];
        anchorIndex = System.Math.Clamp(anchorIndex, 0, n - 1);

        var normals = new Vec3[n];
        var crosses = new Vec3[n];
        var hasSurf = new bool[n];
        SampleCurveSurfaceFrames(rail1, uGrid, useArcLength, normals, crosses, hasSurf);

        if (!hasSurf[anchorIndex])
            return BuildRmfFrames(effRail, tangents, anchorIndex);

        bool TryMakeDarboux(int i, Vec3? prevNormal, out OrthonormalFrame frame)
        {
            frame = default;
            if (!hasSurf[i])
                return false;

            Vec3 t = tangents[i];
            Vec3 nVec = normals[i].ProjectOntoPlane(t);
            if (!nVec.TryUnitize(out Vec3 nUnit))
                return false;

            if (prevNormal.HasValue && Vec3.Dot(nUnit, prevNormal.Value) < 0.0)
                nUnit = -nUnit;

            Vec3 uUnit = Vec3.Cross(nUnit, t).UnitizeOrDefault(BuildPerpendicular(t));
            frame = new OrthonormalFrame(t, uUnit, nUnit);
            return true;
        }

        if (!TryMakeDarboux(anchorIndex, prevNormal: null, out frames[anchorIndex]))
            return BuildRmfFrames(effRail, tangents, anchorIndex);

        for (int i = anchorIndex; i < n - 1; i++)
        {
            if (!TryMakeDarboux(i + 1, frames[i].V, out frames[i + 1]))
                frames[i + 1] = StepDoubleReflection(frames[i], effRail[i], effRail[i + 1], tangents[i + 1]);
        }

        for (int i = anchorIndex; i > 0; i--)
        {
            if (!TryMakeDarboux(i - 1, frames[i].V, out frames[i - 1]))
                frames[i - 1] = StepDoubleReflection(frames[i], effRail[i], effRail[i - 1], tangents[i - 1]);
        }

        return frames;
    }

    private static void SampleCurveSurfaceFrames(
        EdgeBoundaryInput edge,
        double[] targetParams,
        bool useArcLength,
        Vec3[] normals,
        Vec3[] crosses,
        bool[] hasSurf)
    {
        var samples = edge.Samples;
        int m = samples.Length;
        double[] srcParam = BuildSourceParams(samples, useArcLength);

        int cursor = 0;
        for (int k = 0; k < targetParams.Length; k++)
        {
            double t = System.Math.Clamp(targetParams[k], 0.0, 1.0);
            while (cursor < m - 2 && srcParam[cursor + 1] < t)
                cursor++;

            var s0 = samples[cursor];
            var s1 = samples[cursor + 1];
            double t0 = srcParam[cursor];
            double t1 = srcParam[cursor + 1];
            double frac = t1 > t0 + 1e-12 ? System.Math.Clamp((t - t0) / (t1 - t0), 0.0, 1.0) : 0.0;

            if (s0.HasSurface && s1.HasSurface)
            {
                normals[k] = Vec3.Lerp(s0.SurfaceNormal, s1.SurfaceNormal, frac).UnitizeOrDefault(s0.SurfaceNormal);
                crosses[k] = Vec3.Lerp(s0.CrossTangent, s1.CrossTangent, frac).UnitizeOrDefault(s0.CrossTangent);
                hasSurf[k] = true;
            }
            else if (s0.HasSurface)
            {
                normals[k] = s0.SurfaceNormal;
                crosses[k] = s0.CrossTangent;
                hasSurf[k] = true;
            }
            else if (s1.HasSurface)
            {
                normals[k] = s1.SurfaceNormal;
                crosses[k] = s1.CrossTangent;
                hasSurf[k] = true;
            }
        }
    }

    /// <summary>
    /// Computes double-reflection Rotation-Minimizing Frames (Wang et al. 2008) along a sampled rail curve,
    /// propagating smoothly both forward and backward from <paramref name="anchorIndex"/>.
    /// </summary>
    private static OrthonormalFrame[] BuildRmfFrames(Vec3[] pts, Vec3[] tangents, int anchorIndex)
    {
        int n = pts.Length;
        var frames = new OrthonormalFrame[n];
        anchorIndex = System.Math.Clamp(anchorIndex, 0, n - 1);

        Vec3 t0 = tangents[anchorIndex];
        Vec3 u0 = BuildPerpendicular(t0);
        Vec3 v0 = Vec3.Cross(t0, u0).UnitizeOrDefault(BuildPerpendicular(t0));
        frames[anchorIndex] = new OrthonormalFrame(t0, u0, v0);

        for (int i = anchorIndex; i < n - 1; i++)
            frames[i + 1] = StepDoubleReflection(frames[i], pts[i], pts[i + 1], tangents[i + 1]);

        for (int i = anchorIndex; i > 0; i--)
            frames[i - 1] = StepDoubleReflection(frames[i], pts[i], pts[i - 1], tangents[i - 1]);

        return frames;
    }

    private static OrthonormalFrame StepDoubleReflection(
        OrthonormalFrame cur,
        Vec3 pCur,
        Vec3 pNext,
        Vec3 tNext)
    {
        Vec3 v1 = pNext - pCur;
        double c1 = v1.LengthSquared;
        if (c1 <= 1e-18)
        {
            Vec3 uProj = cur.U.ProjectOntoPlane(tNext).UnitizeOrDefault(BuildPerpendicular(tNext));
            Vec3 vProj = Vec3.Cross(tNext, uProj).UnitizeOrDefault(BuildPerpendicular(tNext));
            return new OrthonormalFrame(tNext, uProj, vProj);
        }

        // First reflection across plane perpendicular to chord v1.
        Vec3 rL = cur.U - v1 * (2.0 / c1 * Vec3.Dot(v1, cur.U));
        Vec3 tL = cur.T - v1 * (2.0 / c1 * Vec3.Dot(v1, cur.T));

        // Second reflection aligning tL with tNext.
        Vec3 v2 = tNext - tL;
        double c2 = v2.LengthSquared;
        Vec3 uNext = c2 > 1e-18
            ? rL - v2 * (2.0 / c2 * Vec3.Dot(v2, rL))
            : rL;

        uNext = uNext.ProjectOntoPlane(tNext).UnitizeOrDefault(BuildPerpendicular(tNext));
        Vec3 vNext = Vec3.Cross(tNext, uNext).UnitizeOrDefault(BuildPerpendicular(tNext));
        return new OrthonormalFrame(tNext, uNext, vNext);
    }

    /// <summary>
    /// Builds minimal-rotation chord-aligned frames (T = unit chord R1->R2, U = binormal, V = surface-normal-like)
    /// propagating outward from <paramref name="anchorIndex"/>.
    /// </summary>
    private static OrthonormalFrame[] BuildBiRailFrames(Vec3[] chords, Vec3[] avgTans, int anchorIndex)
    {
        int n = chords.Length;
        var frames = new OrthonormalFrame[n];
        anchorIndex = System.Math.Clamp(anchorIndex, 0, n - 1);

        Vec3 x0 = chords[anchorIndex];
        Vec3 z0 = Vec3.Cross(avgTans[anchorIndex], x0).UnitizeOrDefault(BuildPerpendicular(x0));
        Vec3 y0 = Vec3.Cross(z0, x0).UnitizeOrDefault(BuildPerpendicular(x0));
        frames[anchorIndex] = new OrthonormalFrame(x0, y0, z0);

        for (int i = anchorIndex; i < n - 1; i++)
            frames[i + 1] = StepChordAlignedFrame(frames[i], chords[i + 1]);

        for (int i = anchorIndex; i > 0; i--)
            frames[i - 1] = StepChordAlignedFrame(frames[i], chords[i - 1]);

        return frames;
    }

    private static OrthonormalFrame StepChordAlignedFrame(OrthonormalFrame prev, Vec3 nextChord)
    {
        // Minimal rotation transporting prev.T -> nextChord (Rodriguez / reflection on unit sphere).
        Vec3 zTransported = TransportVectorBetweenUnitAxes(prev.V, prev.T, nextChord);
        Vec3 zNext = zTransported.ProjectOntoPlane(nextChord).UnitizeOrDefault(BuildPerpendicular(nextChord));
        Vec3 yNext = Vec3.Cross(zNext, nextChord).UnitizeOrDefault(BuildPerpendicular(nextChord));
        return new OrthonormalFrame(nextChord, yNext, zNext);
    }

    private static Vec3 TransportVectorBetweenUnitAxes(Vec3 vec, Vec3 fromAxis, Vec3 toAxis)
    {
        double dot = System.Math.Clamp(Vec3.Dot(fromAxis, toAxis), -1.0, 1.0);
        if (dot > 1.0 - 1e-12)
            return vec;

        Vec3 cross = Vec3.Cross(fromAxis, toAxis);
        double sinAngle = cross.Length;
        if (sinAngle <= 1e-12)
            return vec;

        Vec3 axis = cross / sinAngle;
        double angle = System.Math.Atan2(sinAngle, dot);
        return RotateAroundAxis(vec, axis, angle);
    }

    private static Vec3 TransformFrameVector(Vec3 vec, OrthonormalFrame src, OrthonormalFrame dst)
    {
        double cT = Vec3.Dot(vec, src.T);
        double cU = Vec3.Dot(vec, src.U);
        double cV = Vec3.Dot(vec, src.V);
        return dst.T * cT + dst.U * cU + dst.V * cV;
    }

    private static Vec3 RotateAroundAxis(Vec3 v, Vec3 unitAxis, double angleRad)
    {
        double c = System.Math.Cos(angleRad);
        double s = System.Math.Sin(angleRad);
        return v * c + Vec3.Cross(unitAxis, v) * s + unitAxis * (Vec3.Dot(unitAxis, v) * (1.0 - c));
    }

    private static Vec3 BuildPerpendicular(Vec3 unitVec)
    {
        Vec3 refAxis = System.Math.Abs(unitVec.Z) < 0.85 ? Vec3.ZAxis : Vec3.XAxis;
        return Vec3.Cross(unitVec, refAxis).UnitizeOrDefault(Vec3.YAxis);
    }

    private static Vec3[] ComputePolylineUnitTangents(Vec3[] pts)
    {
        int n = pts.Length;
        var tans = new Vec3[n];
        Vec3 lastValid = Vec3.XAxis;

        for (int i = 0; i < n; i++)
        {
            Vec3 d;
            if (i == 0)
            {
                d = n >= 3
                    ? (-3.0 * pts[0] + 4.0 * pts[1] - pts[2])
                    : pts[System.Math.Min(1, n - 1)] - pts[0];
            }
            else if (i == n - 1)
            {
                d = n >= 3
                    ? (3.0 * pts[n - 1] - 4.0 * pts[n - 2] + pts[n - 3])
                    : pts[n - 1] - pts[System.Math.Max(0, n - 2)];
            }
            else
            {
                d = pts[i + 1] - pts[i - 1];
            }

            if (d.TryUnitize(out Vec3 unit))
            {
                tans[i] = unit;
                lastValid = unit;
            }
            else
            {
                tans[i] = lastValid;
            }
        }

        // Backfill any leading degenerate stations.
        for (int i = n - 2; i >= 0; i--)
        {
            if (tans[i].LengthSquared < 0.5)
                tans[i] = tans[i + 1];
        }

        return tans;
    }

    private static double[] BuildSourceParams(EdgeSample[] samples, bool useArcLength)
    {
        int m = samples.Length;
        var srcParam = new double[m];

        if (useArcLength)
        {
            srcParam[0] = 0.0;
            double total = 0.0;
            for (int i = 1; i < m; i++)
            {
                total += Vec3.Distance(samples[i - 1].Position, samples[i].Position);
                srcParam[i] = total;
            }

            if (total > 1e-12)
            {
                for (int i = 1; i < m - 1; i++)
                    srcParam[i] /= total;
                srcParam[m - 1] = 1.0;
            }
            else
            {
                for (int i = 0; i < m; i++)
                    srcParam[i] = (double)i / System.Math.Max(1, m - 1);
            }
        }
        else
        {
            for (int i = 0; i < m; i++)
                srcParam[i] = System.Math.Clamp(samples[i].NormalizedU, 0.0, 1.0);
        }

        return srcParam;
    }

    internal static Vec3[] SampleCurvePositions(EdgeBoundaryInput edge, double[] targetParams, bool useArcLength)
    {
        var samples = edge.Samples;
        int m = samples.Length;
        var srcParam = BuildSourceParams(samples, useArcLength);

        var result = new Vec3[targetParams.Length];
        int cursor = 0;
        for (int k = 0; k < targetParams.Length; k++)
        {
            double t = System.Math.Clamp(targetParams[k], 0.0, 1.0);
            while (cursor < m - 2 && srcParam[cursor + 1] < t)
                cursor++;

            double t0 = srcParam[cursor];
            double t1 = srcParam[cursor + 1];
            double frac = t1 > t0 + 1e-12 ? System.Math.Clamp((t - t0) / (t1 - t0), 0.0, 1.0) : 0.0;
            result[k] = Vec3.Lerp(samples[cursor].Position, samples[cursor + 1].Position, frac);
        }

        return result;
    }

    private static Vec3 EvaluatePolylineAtFrac(Vec3[] pts, double frac)
    {
        frac = System.Math.Clamp(frac, 0.0, 1.0);
        if (pts.Length == 0)
            return Vec3.Zero;
        if (pts.Length == 1 || frac <= 0.0)
            return pts[0];
        if (frac >= 1.0)
            return pts[^1];

        double scaled = frac * (pts.Length - 1);
        int idx = System.Math.Clamp((int)System.Math.Floor(scaled), 0, pts.Length - 2);
        double alpha = scaled - idx;
        return Vec3.Lerp(pts[idx], pts[idx + 1], alpha);
    }

    private static double[] CreateUniformParams(int count)
    {
        var arr = new double[count];
        for (int i = 0; i < count; i++)
            arr[i] = (double)i / (count - 1);
        return arr;
    }
}
