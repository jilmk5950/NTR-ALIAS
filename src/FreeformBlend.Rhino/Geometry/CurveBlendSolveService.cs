using System;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Persistence;
using Rhino;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Geometry;

/// <summary>
/// Evaluated Freeform Curve Blend result ready for viewport conduit display, interactive handle anchoring,
/// diagnostics, and committing to RhinoDoc. Callers must dispose this instance when done.
/// </summary>
public sealed class RhinoCurveBlendOutput : IDisposable
{
    public required CurveBlendSolveResult SolveResult { get; init; }
    public required NurbsCurve Curve { get; init; }

    public required CurveEndpointConstraint Side1Constraint { get; init; }
    public required CurveEndpointConstraint Side2Constraint { get; init; }

    /// <summary>Resolved anchor references (Side2Anchor.CurveParamT reflects ClosestPoint lock when enabled).</summary>
    public required CurveAnchorRef ResolvedSide1Anchor { get; init; }
    public required CurveAnchorRef ResolvedSide2Anchor { get; init; }

    /// <summary>Owned input anchor curve copies for viewport highlighting and ray-projection dragging.</summary>
    public required Curve Side1InputCurve { get; init; }
    public required Curve Side2InputCurve { get; init; }

    /// <summary>Control points of the solved single-span Bezier blend curve in Rhino Point3d coordinates.</summary>
    public required Point3d[] ControlPoints { get; init; }

    public Point3d Side1Point { get; init; }
    public Point3d Side2Point { get; init; }

    /// <summary>Resolved departure unit tangents (post-alignment and post-Planar projection).</summary>
    public Vector3d Side1DepartureTangent { get; init; }
    public Vector3d Side2DepartureTangent { get; init; }

    /// <summary>Input curve unit tangents at the blend points.</summary>
    public Vector3d Side1CurveTangent { get; init; }
    public Vector3d Side2CurveTangent { get; init; }

    /// <summary>Solved first hull segment lengths ||P1 - P0|| and ||Pd-1 - Pd|| (0 when corresponding side is G0).</summary>
    public double Side1FirstHullLength { get; init; }
    public double Side2FirstHullLength { get; init; }

    public double ChordLength { get; init; }

    public bool Side1WasRebuilt { get; init; }
    public bool Side2WasRebuilt { get; init; }

    public CurveContinuityMetrics Metrics => SolveResult.Metrics;
    public int EffectiveDegree => SolveResult.EffectiveDegree;
    public CurveBlendControlMode EffectiveBlendControl => SolveResult.EffectiveBlendControl;
    public bool PlanarGrazingWarning => SolveResult.PlanarGrazingWarning;
    public bool Side1HasSurface => Side1Constraint.HasSurface;
    public bool Side2HasSurface => Side2Constraint.HasSurface;

    public void Dispose()
    {
        Curve.Dispose();
        Side1InputCurve.Dispose();
        Side2InputCurve.Dispose();
    }
}

/// <summary>
/// Central Rhino service evaluating a CurveBlendDefinition into a RhinoCurveBlendOutput.
/// </summary>
public static class CurveBlendSolveService
{
    /// <summary>
    /// Verifies that both parent anchor objects referenced by the definition still exist in the document.
    /// </summary>
    public static bool CanSolve(RhinoDoc doc, CurveBlendDefinition def, out string? missingReason)
    {
        missingReason = null;
        if (doc is null || def is null)
        {
            missingReason = "Invalid document or curve blend definition.";
            return false;
        }

        if (!def.Side1Anchor.IsValid || !def.Side2Anchor.IsValid)
        {
            missingReason = "Missing Side 1 or Side 2 anchor reference.";
            return false;
        }

        if (doc.Objects.FindId(def.Side1Anchor.ObjectId) is null)
        {
            missingReason = "Side 1 parent object was not found in the document.";
            return false;
        }

        if (doc.Objects.FindId(def.Side2Anchor.ObjectId) is null)
        {
            missingReason = "Side 2 parent object was not found in the document.";
            return false;
        }

        return true;
    }

    public static bool TrySolve(
        RhinoDoc doc,
        CurveBlendDefinition def,
        out RhinoCurveBlendOutput? output,
        out string? error)
    {
        output = null;
        error = null;

        if (!CanSolve(doc, def, out string? missingReason))
        {
            error = missingReason;
            return false;
        }

        NurbsCurve? nurbsCurve = null;
        Curve? side1CurveCopy = null;
        Curve? side2CurveCopy = null;
        bool transferredToOutput = false;

        try
        {
            var parameters = def.Parameters;
            CurveAnchorRef anchor1 = def.Side1Anchor;
            CurveAnchorRef anchor2 = def.Side2Anchor;

            if (parameters.ClosestPoint &&
                RhinoCurveEndpointSampler.TryEvaluateAnchorPoint(doc, anchor1, out Point3d side1PointForClosest) &&
                RhinoCurveEndpointSampler.TryComputeClosestPointFraction(doc, anchor2, side1PointForClosest, out double closestT2))
            {
                anchor2 = anchor2 with { CurveParamT = closestT2 };
            }

            Point3d? hintForSide1 = anchor1.Kind == CurveAnchorKind.SurfaceIsoparm &&
                RhinoCurveEndpointSampler.TryEvaluateAnchorPoint(doc, anchor2, out Point3d side2HintPt)
                ? side2HintPt
                : null;

            using SampledCurveEndpoint sampled1 = RhinoCurveEndpointSampler.SampleFromDoc(
                doc, anchor1, rebuild: parameters.Rebuild, oppositeHintPoint: hintForSide1);

            Point3d? hintForSide2 = anchor2.Kind == CurveAnchorKind.SurfaceIsoparm
                ? sampled1.Point
                : null;

            using SampledCurveEndpoint sampled2 = RhinoCurveEndpointSampler.SampleFromDoc(
                doc, anchor2, rebuild: parameters.Rebuild, oppositeHintPoint: hintForSide2);

            CurveBlendSolveResult solveResult = CurveBlendSolver.Solve(
                sampled1.Constraint,
                sampled2.Constraint,
                parameters);

            nurbsCurve = RhinoCurveBuilder.ToNurbsCurve(solveResult.Curve);

            side1CurveCopy = sampled1.AnchorCurve.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate Side 1 input curve.");
            side2CurveCopy = sampled2.AnchorCurve.DuplicateCurve()
                ?? throw new InvalidOperationException("Failed to duplicate Side 2 input curve.");

            Vec3[] coreCps = solveResult.Curve.ControlPoints;
            var controlPoints = new Point3d[coreCps.Length];
            for (int i = 0; i < coreCps.Length; i++)
                controlPoints[i] = RhinoEdgeSampler.ToPoint3d(coreCps[i]);

            Point3d p1 = sampled1.Point;
            Point3d p2 = sampled2.Point;
            double chordLength = p1.DistanceTo(p2);

            double s1HullLen = parameters.Side1Continuity >= ContinuityOrder.G1 && controlPoints.Length >= 2
                ? controlPoints[0].DistanceTo(controlPoints[1])
                : 0.0;
            double s2HullLen = parameters.Side2Continuity >= ContinuityOrder.G1 && controlPoints.Length >= 2
                ? controlPoints[^1].DistanceTo(controlPoints[^2])
                : 0.0;

            output = new RhinoCurveBlendOutput
            {
                SolveResult = solveResult,
                Curve = nurbsCurve,
                Side1Constraint = sampled1.Constraint,
                Side2Constraint = sampled2.Constraint,
                ResolvedSide1Anchor = sampled1.ResolvedAnchor,
                ResolvedSide2Anchor = sampled2.ResolvedAnchor,
                Side1InputCurve = side1CurveCopy,
                Side2InputCurve = side2CurveCopy,
                ControlPoints = controlPoints,
                Side1Point = p1,
                Side2Point = p2,
                Side1DepartureTangent = RhinoEdgeSampler.ToVector3d(solveResult.Side1DepartureTangent),
                Side2DepartureTangent = RhinoEdgeSampler.ToVector3d(solveResult.Side2DepartureTangent),
                Side1CurveTangent = sampled1.CurveTangent,
                Side2CurveTangent = sampled2.CurveTangent,
                Side1FirstHullLength = s1HullLen,
                Side2FirstHullLength = s2HullLen,
                ChordLength = chordLength,
                Side1WasRebuilt = sampled1.WasRebuilt,
                Side2WasRebuilt = sampled2.WasRebuilt
            };

            transferredToOutput = true;
            return true;
        }
        catch (Exception ex)
        {
            error = ex.Message;
            return false;
        }
        finally
        {
            if (!transferredToOutput)
            {
                nurbsCurve?.Dispose();
                side1CurveCopy?.Dispose();
                side2CurveCopy?.Dispose();
            }
        }
    }
}
