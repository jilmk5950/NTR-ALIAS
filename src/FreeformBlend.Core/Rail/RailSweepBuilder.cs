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

    /// <summary>
    /// Builds the kinematic sweep prior control net of size (nU x nV) for the given target knot vectors.
    /// </summary>
    public static Vec3[,] BuildSweepPriorNet(
        RailBoundaryInput input,
        RailParameters parameters,
        int uDeg,
        double[] uKnots,
        int vDeg,
        double[] vKnots)
    {
        int nU = uKnots.Length - uDeg - 1;
        int nV = vKnots.Length - vDeg - 1;

        int gridU = System.Math.Clamp(System.Math.Max(nU * 3 + 1, 25), 25, 97);
        int gridV = System.Math.Clamp(System.Math.Max(nV * 3 + 1, 25), 25, 97);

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
        Vec3[] rail1Pts = SampleCurvePositions(input.Rail1, uGrid, useArcLength: rail1Rebuild || proportionalRails);
        Vec3[]? rail2Pts = parameters.HasRail2 && input.Rail2 is not null
            ? SampleCurvePositions(input.Rail2, uGrid, useArcLength: rail2Rebuild || proportionalRails)
            : null;

        Vec3[,] gridPts = parameters.IsMonoRail
            ? BuildMonoRailGrid(input, parameters, uGrid, vGrid, gen1Pts, gen2Pts, rail1Pts)
            : BuildBiRailGrid(parameters, uGrid, vGrid, gen1Pts, gen2Pts, rail1Pts, rail2Pts!);

        return FitGridToControlNet(gridPts, uGrid, vGrid, uDeg, uKnots, vDeg, vKnots);
    }

    /// <summary>
    /// Smooth C-infinity Mobius blend weight for Gen 2 along u in [0, 1].
    /// Alias Gen. Blend Value semantics:
    ///   0.5 -> equal influence at u = 0.5
    ///   -> 1.0 -> stronger Gen 1 influence (midpoint shifts toward u = 1)
    ///   -> 0.0 -> stronger Gen 2 influence (midpoint shifts toward u = 0)
    ///   0.0 and 1.0 still retain a minimum smooth transition.
    /// </summary>
    public static double EvaluateGen2BlendWeight(double u, double genBlendValue)
    {
        u = System.Math.Clamp(u, 0.0, 1.0);
        double beta = System.Math.Clamp(genBlendValue, 0.0, 1.0);
        if (System.Math.Abs(beta - 0.5) < 1e-12)
            return u;

        // Map beta in [0, 1] -> bEff in [0.15, 0.85] inverted so larger beta means smaller Gen2 weight at u=0.5.
        double bEff = 0.15 + 0.70 * (1.0 - beta);
        double num = bEff * u;
        double den = (1.0 - bEff) * (1.0 - u) + num;
        return den > 1e-15 ? num / den : u;
    }

    private static Vec3[,] BuildMonoRailGrid(
        RailBoundaryInput input,
        RailParameters parameters,
        double[] uGrid,
        double[] vGrid,
        Vec3[] gen1Pts,
        Vec3[]? gen2Pts,
        Vec3[] rail1Pts)
    {
        int nu = uGrid.Length;
        int nv = vGrid.Length;

        // Determine attachment point on Gen 1 (at MonoGen1AttachV) and Rail 1 (at MonoRail1AttachU).
        Vec3 gen1AttachPt = EvaluatePolylineAtFrac(gen1Pts, input.MonoGen1AttachV);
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
        OrthonormalFrame[] frames = BuildRmfFrames(effRail, railTangents, anchorIndex: attachIdx);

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
        RailParameters parameters,
        double[] uGrid,
        double[] vGrid,
        Vec3[] gen1Pts,
        Vec3[]? gen2Pts,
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
    /// </summary>
    private static Vec3[,] FitGridToControlNet(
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

        // Pass 1: Fit each constant-v row along U.
        var temp = new Vec3[nU, nv];
        var rowPts = new Vec3[nu];
        for (int c = 0; c < nv; c++)
        {
            for (int r = 0; r < nu; r++)
                rowPts[r] = gridPts[r, c];

            Vec3[] fittedRow = BSplineBasis.FitCurvePinnedEnds(uGrid, rowPts, uDeg, uKnots, fairingWeight: 0.0, autoD3Weight: autoD3U);
            for (int i = 0; i < nU; i++)
                temp[i, c] = fittedRow[i];
        }

        // Pass 2: Fit each U control column along V.
        var cps = new Vec3[nU, nV];
        var colPts = new Vec3[nv];
        for (int i = 0; i < nU; i++)
        {
            for (int c = 0; c < nv; c++)
                colPts[c] = temp[i, c];

            Vec3[] fittedCol = BSplineBasis.FitCurvePinnedEnds(vGrid, colPts, vDeg, vKnots, fairingWeight: 0.0, autoD3Weight: autoD3V);
            for (int j = 0; j < nV; j++)
                cps[i, j] = fittedCol[j];
        }

        return cps;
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

    private static Vec3[] SampleCurvePositions(EdgeBoundaryInput edge, double[] targetParams, bool useArcLength)
    {
        var samples = edge.Samples;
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
