using System;
using System.Drawing;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Shared math, screen-space hit-testing, jump-free incremental scalar dragging,
/// ray-axis / ray-plane / ray-curve projection, and right-click confirm primitives
/// for non-blocking Rhino <see cref="Rhino.UI.MouseCallback"/> handle controllers.
/// </summary>
public static class MouseDragPrimitives
{
    public const double DefaultHitRadiusPixels = 16.0;
    public const double CtrlFineMultiplier = 0.15;
    public const double RightClickMoveThresholdPx = 5.0;
    public const double RightClickMaxMovePxSq = RightClickMoveThresholdPx * RightClickMoveThresholdPx;

    /// <summary>
    /// Converts a [0, 100] drag sensitivity damping setting into a smooth movement multiplier in [0.02, 1.0].
    /// 0 = 1.0x (1:1 default), 50 = ~0.14x, 100 = 0.02x (ultra-fine).
    /// </summary>
    public static double ComputeDragSensitivityMultiplier(double damping0To100)
    {
        double s = System.Math.Clamp(damping0To100, 0.0, 100.0);
        if (s <= 0.0)
            return 1.0;
        return System.Math.Pow(0.02, s / 100.0);
    }

    /// <summary>Wraps an angular difference in degrees into [-180, +180].</summary>
    public static double WrapSignedDegrees(double deg)
    {
        double a = (deg + 180.0) % 360.0;
        if (a < 0.0)
            a += 360.0;
        return a - 180.0;
    }

    public static void SeedDragScalar(
        ref bool hasLastSample,
        ref double lastRawScalar,
        ref double accumulatedScalar,
        double rawScalar,
        double initialAccumulated)
    {
        hasLastSample = true;
        lastRawScalar = rawScalar;
        accumulatedScalar = initialAccumulated;
    }

    public static double AdvanceScaledScalar(
        ref bool hasLastSample,
        ref double lastRawScalar,
        ref double accumulatedScalar,
        double rawScalar,
        double fallbackInitial,
        double sensitivity,
        double minVal = double.NegativeInfinity,
        double maxVal = double.PositiveInfinity,
        bool isAngleDeg = false)
    {
        if (!hasLastSample)
        {
            SeedDragScalar(
                ref hasLastSample,
                ref lastRawScalar,
                ref accumulatedScalar,
                rawScalar,
                System.Math.Clamp(fallbackInitial, minVal, maxVal));
            return accumulatedScalar;
        }

        double delta = isAngleDeg
            ? WrapSignedDegrees(rawScalar - lastRawScalar)
            : (rawScalar - lastRawScalar);
        lastRawScalar = rawScalar;
        accumulatedScalar = System.Math.Clamp(accumulatedScalar + delta * sensitivity, minVal, maxVal);
        return accumulatedScalar;
    }

    public static double Dist2D(double dx, double dy) => System.Math.Sqrt(dx * dx + dy * dy);

    public static double DistanceToSegment2D(double px, double py, double ax, double ay, double bx, double by)
    {
        double abx = bx - ax;
        double aby = by - ay;
        double lenSq = abx * abx + aby * aby;
        if (lenSq < 1e-6)
            return Dist2D(px - ax, py - ay);
        double t = System.Math.Clamp(((px - ax) * abx + (py - ay) * aby) / lenSq, 0.0, 1.0);
        return Dist2D(px - (ax + t * abx), py - (ay + t * aby));
    }

    public static bool IsInFrontOfCamera(RhinoViewport viewport, Point3d worldPt)
    {
        if (!worldPt.IsValid)
            return false;
        if (!viewport.IsPerspectiveProjection)
            return true;
        return Vector3d.Multiply(worldPt - viewport.CameraLocation, viewport.CameraDirection) > 0.0;
    }

    public static bool TryHitTestPoint(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Point3d worldPt,
        double maxRadiusPx,
        out double pixelDistance)
    {
        pixelDistance = double.MaxValue;
        if (!IsInFrontOfCamera(viewport, worldPt))
            return false;

        Point2d clientPt = viewport.WorldToClient(worldPt);
        if (!clientPt.IsValid)
            return false;

        pixelDistance = Dist2D(clientPt.X - screenX, clientPt.Y - screenY);
        return pixelDistance < maxRadiusPx;
    }

    public static bool TryHitTestSegment(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Point3d segStart,
        Point3d segEnd,
        double maxRadiusPx,
        out double pixelDistance)
    {
        pixelDistance = double.MaxValue;
        if (!IsInFrontOfCamera(viewport, segStart) || !IsInFrontOfCamera(viewport, segEnd))
            return false;

        Point2d cA = viewport.WorldToClient(segStart);
        Point2d cB = viewport.WorldToClient(segEnd);
        if (!cA.IsValid || !cB.IsValid)
            return false;

        pixelDistance = DistanceToSegment2D(screenX, screenY, cA.X, cA.Y, cB.X, cB.Y);
        return pixelDistance < maxRadiusPx;
    }

    /// <summary>
    /// Computes the signed closest-point projection parameter along a 3D line (origin + t * unitAxis)
    /// against a viewport mouse ray, guarding against near-parallel camera rays.
    /// </summary>
    public static bool TryComputeSignedAxisProjection(
        Line mouseRay,
        Point3d origin,
        Vector3d unitAxis,
        out double projection)
    {
        projection = 0.0;
        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = unitAxis;
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line axisLine = new(origin, origin + axisDir);
        if (!Intersection.LineLine(axisLine, mouseRay, out double tAxis, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        projection = tAxis;
        return double.IsFinite(projection);
    }

    /// <summary>
    /// Computes the dimensionless multiplier t along a 3D handle line of length <paramref name="baseLength"/>.
    /// </summary>
    public static bool TryComputeAxisDragFactor(
        Line mouseRay,
        Point3d origin,
        Vector3d axis,
        double baseLength,
        out double factor)
    {
        factor = 1.0;
        if (baseLength <= 1e-8)
            return false;

        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = axis;
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line handleLine = new(origin, origin + axisDir * baseLength);
        if (!Intersection.LineLine(handleLine, mouseRay, out double tHandle, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        factor = tHandle;
        return double.IsFinite(factor);
    }

    /// <summary>
    /// Computes the signed world distance from <paramref name="origin"/> along <paramref name="unitAxis"/>
    /// for the current viewport cursor position. Uses exact 3D ray-axis line intersection when the camera ray
    /// is sufficiently transverse to the axis (|dot| &lt;= 0.95), and seamlessly falls back to 2D screen-space
    /// axis projection converted via world-units-per-pixel when viewing nearly head-on so handles never stall.
    /// </summary>
    public static bool TryComputeAxisDragDistance(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        Point3d origin,
        Vector3d unitAxis,
        out double worldDist)
    {
        worldDist = 0.0;
        if (!origin.IsValid)
            return false;

        Vector3d axisDir = unitAxis;
        if (!axisDir.Unitize())
            return false;

        Vector3d rayDir = mouseRay.Direction;
        if (rayDir.Unitize() && System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) <= 0.95)
        {
            Line axisLine = new(origin, origin + axisDir);
            if (Intersection.LineLine(axisLine, mouseRay, out double tAxis, out _, tolerance: 0.0, finiteSegments: false) &&
                double.IsFinite(tAxis))
            {
                worldDist = tAxis;
                return true;
            }
        }

        // Near head-on fallback: project screen delta onto the projected 2D axis (or screen X if degenerate).
        double worldPerPx = ConduitPrimitives.EstimateWorldUnitsPerPixel(viewport, origin);
        Point2d o2d = viewport.WorldToClient(origin);
        if (!o2d.IsValid)
            return false;

        double step = System.Math.Max(worldPerPx * 20.0, 1e-3);
        Point2d p2d = viewport.WorldToClient(origin + axisDir * step);
        double dirX = p2d.IsValid ? (p2d.X - o2d.X) : 1.0;
        double dirY = p2d.IsValid ? (p2d.Y - o2d.Y) : 0.0;
        double len2d = Dist2D(dirX, dirY);
        if (len2d > 1e-3 && double.IsFinite(len2d))
        {
            dirX /= len2d;
            dirY /= len2d;
        }
        else
        {
            dirX = 1.0;
            dirY = 0.0;
        }

        double pxProj = (screenX - o2d.X) * dirX + (screenY - o2d.Y) * dirY;
        worldDist = pxProj * worldPerPx;
        return double.IsFinite(worldDist);
    }

    /// <summary>Intersects a viewport mouse ray with a 3D plane, rejecting grazing camera angles.</summary>
    public static bool TryIntersectRayPlane(Line mouseRay, Plane plane, out Point3d hitPt)
    {
        hitPt = Point3d.Unset;
        Vector3d dir = mouseRay.Direction;
        if (!dir.Unitize() || System.Math.Abs(Vector3d.Multiply(dir, plane.Normal)) < 0.04)
            return false;

        if (!Intersection.LinePlane(mouseRay, plane, out double t))
            return false;

        hitPt = mouseRay.PointAt(t);
        return hitPt.IsValid;
    }

    /// <summary>
    /// Projects a viewport mouse ray onto a curve's normalized [0, 1] fraction (either by arc-length or domain parameter)
    /// using coarse-80 + fine-20 search.
    /// </summary>
    public static bool TryProjectRayToCurveFraction(
        Line mouseRay,
        Curve? curve,
        bool byArcLength,
        out double fraction)
    {
        fraction = 0.0;
        if (curve is null)
            return false;

        const int coarseSteps = 80;
        const int fineSteps = 20;
        double bestDistSq = double.MaxValue;
        double bestFrac = 0.0;

        Point3d EvalAt(double f)
        {
            if (byArcLength && curve.NormalizedLengthParameter(f, out double tl))
                return curve.PointAt(tl);
            return curve.PointAt(curve.Domain.ParameterAt(f));
        }

        for (int i = 0; i <= coarseSteps; i++)
        {
            double f = (double)i / coarseSteps;
            Point3d pt = EvalAt(f);
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        double lo = System.Math.Max(0.0, bestFrac - 1.0 / coarseSteps);
        double hi = System.Math.Min(1.0, bestFrac + 1.0 / coarseSteps);
        for (int i = 0; i <= fineSteps; i++)
        {
            double f = lo + (hi - lo) * i / fineSteps;
            Point3d pt = EvalAt(f);
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        fraction = System.Math.Clamp(bestFrac, 0.0, 1.0);
        return true;
    }
}

/// <summary>
/// Stateful jump-free incremental scalar drag tracker wrapping <see cref="MouseDragPrimitives"/>.
/// </summary>
public struct ScalarDragTracker
{
    private bool _hasLast;
    private double _lastRaw;
    private double _accumulated;

    public readonly bool HasSeed => _hasLast;
    public readonly double Accumulated => _accumulated;

    public void Reset()
    {
        _hasLast = false;
        _lastRaw = 0.0;
        _accumulated = 0.0;
    }

    public void Seed(double rawScalar, double initialAccumulated) =>
        MouseDragPrimitives.SeedDragScalar(ref _hasLast, ref _lastRaw, ref _accumulated, rawScalar, initialAccumulated);

    public double Advance(
        double rawScalar,
        double fallbackInitial,
        double sensitivity,
        double minVal = double.NegativeInfinity,
        double maxVal = double.PositiveInfinity,
        bool isAngleDeg = false) =>
        MouseDragPrimitives.AdvanceScaledScalar(
            ref _hasLast, ref _lastRaw, ref _accumulated,
            rawScalar, fallbackInitial, sensitivity, minVal, maxVal, isAngleDeg);
}

/// <summary>
/// Distinguishes a quick Rhino-style right-click confirm (&lt; 5px pointer motion) from a right-drag viewport orbit.
/// </summary>
public struct RightClickConfirmTracker
{
    private bool _pending;
    private System.Drawing.Point _downPoint;

    public void Reset() => _pending = false;

    public void Begin(System.Drawing.Point viewportPoint)
    {
        _pending = true;
        _downPoint = viewportPoint;
    }

    public void TrackMove(System.Drawing.Point viewportPoint)
    {
        if (!_pending)
            return;

        double dx = viewportPoint.X - _downPoint.X;
        double dy = viewportPoint.Y - _downPoint.Y;
        if (dx * dx + dy * dy > MouseDragPrimitives.RightClickMaxMovePxSq)
            _pending = false;
    }

    public bool TryConfirmOnRelease(System.Drawing.Point viewportPoint)
    {
        if (!_pending)
            return false;

        _pending = false;
        double dx = viewportPoint.X - _downPoint.X;
        double dy = viewportPoint.Y - _downPoint.Y;
        return dx * dx + dy * dy <= MouseDragPrimitives.RightClickMaxMovePxSq;
    }
}
