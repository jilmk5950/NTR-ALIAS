using System;
using System.Collections.Generic;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Display;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// DisplayConduit for <c>FreeformSymmetricModeling</c>:
/// draws the translucent symmetry plane grid, optional 2-point axis line / 3-point markers,
/// live rubber-band plane preview during interactive point picking, Master vs. Slave CV hulls,
/// original ghost wireframe, and a clickable 2D viewport pill to flip Master Side.
/// </summary>
public sealed class SymmetricModelingDisplayConduit : DisplayConduit, IDisposable
{
    private static readonly Color PlaneBorderColor = Color.FromArgb(170, 95, 195, 245);
    private static readonly Color PlaneGridColor = Color.FromArgb(90, 95, 195, 245);
    private static readonly Color AxisLineColor = Color.FromArgb(255, 225, 85);
    private static readonly Color GhostWireColor = Color.FromArgb(145, 85, 210, 120);
    private static readonly Color MasterHullColor = Color.FromArgb(45, 215, 165);
    private static readonly Color SlaveHullColor = Color.FromArgb(245, 155, 55);
    private static readonly Color CenterCvColor = Color.FromArgb(255, 245, 110);

    private readonly DisplayMaterial _planeMaterial;
    private readonly DisplayMaterial _livePickPlaneMaterial;
    private bool _disposed;

    public SymmetricModelingParameters Parameters { get; set; } = new();
    public SymmetricModelingBatchOutput? Output { get; set; }
    public HashSet<Guid> HiddenOriginalObjectIds { get; } = new();
    public bool ShowSymmetryPlane { get; set; } = true;
    public bool ShowControlHull { get; set; } = true;
    public bool ShowOriginalGhost { get; set; } = true;
    public bool IsPillHovered { get; set; }

    // Live interactive 2-point / 3-point picking overlay
    public bool HasLivePickPreview { get; set; }
    public SymmetryPlaneSpec LivePickPlane { get; set; } = SymmetryPlaneSpec.WorldXZ;
    public Point3d LivePickPoint1 { get; set; } = Point3d.Unset;
    public Point3d LivePickPoint2 { get; set; } = Point3d.Unset;
    public Point3d LivePickPoint3 { get; set; } = Point3d.Unset;

    public SymmetricModelingDisplayConduit()
    {
        _planeMaterial = new DisplayMaterial(Color.FromArgb(135, 205, 245), transparency: 0.88)
        {
            BackDiffuse = Color.FromArgb(135, 205, 245),
            BackTransparency = 0.88,
            Emission = Color.FromArgb(100, 180, 235),
            BackEmission = Color.FromArgb(100, 180, 235),
            Specular = Color.Black,
            BackSpecular = Color.Black,
            Shine = 0.0,
            IsTwoSided = true
        };

        _livePickPlaneMaterial = new DisplayMaterial(Color.FromArgb(245, 215, 90), transparency: 0.84)
        {
            BackDiffuse = Color.FromArgb(245, 215, 90),
            BackTransparency = 0.84,
            Emission = Color.FromArgb(220, 185, 65),
            BackEmission = Color.FromArgb(220, 185, 65),
            Specular = Color.Black,
            BackSpecular = Color.Black,
            Shine = 0.0,
            IsTwoSided = true
        };
    }

    public void Dispose()
    {
        if (_disposed)
            return;
        _disposed = true;
        Enabled = false;
        _planeMaterial.Dispose();
        _livePickPlaneMaterial.Dispose();
    }

    public bool TryGetMasterPillHitRect(RhinoViewport viewport, out RectangleF rect, out string labelText)
    {
        rect = RectangleF.Empty;
        labelText = string.Empty;

        if (Output is null || !Output.PillAnchorPoint.IsValid)
            return false;

        Point2d screenPt = viewport.WorldToClient(Output.PillAnchorPoint);
        if (!screenPt.IsValid)
            return false;

        string sideName = Parameters.MasterSide == SymmetryMasterSide.Start ? "Start" : "End";
        labelText = Output.AllAlreadySymmetric
            ? $"Symmetric ({sideName})"
            : $"Master: {sideName} [Flip]";

        float width = System.Math.Max(118f, labelText.Length * 6.8f + 16f);
        float height = 22f;
        rect = new RectangleF(
            (float)screenPt.X - width * 0.5f,
            (float)screenPt.Y - height - 10f,
            width,
            height);
        return true;
    }

    protected override void ObjectCulling(CullObjectEventArgs e)
    {
        if (e.RhinoObject is not null && HiddenOriginalObjectIds.Contains(e.RhinoObject.Id))
            e.CullObject = true;
    }

    protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
    {
        if (Output is not null)
        {
            double h = Output.PlaneHalfExtent;
            var p = Output.PlaneCenter;
            e.IncludeBoundingBox(new BoundingBox(
                new Point3d(p.X - h, p.Y - h, p.Z - h),
                new Point3d(p.X + h, p.Y + h, p.Z + h)));
        }

        if (HasLivePickPreview)
        {
            if (LivePickPoint1.IsValid) e.IncludeBoundingBox(new BoundingBox(LivePickPoint1, LivePickPoint1));
            if (LivePickPoint2.IsValid) e.IncludeBoundingBox(new BoundingBox(LivePickPoint2, LivePickPoint2));
            if (LivePickPoint3.IsValid) e.IncludeBoundingBox(new BoundingBox(LivePickPoint3, LivePickPoint3));
        }
    }

    protected override void PostDrawObjects(DrawEventArgs e)
    {
        if (HasLivePickPreview)
        {
            double extent = Output is not null ? Output.PlaneHalfExtent : 15.0;
            Point3d center = Output is not null ? Output.PlaneCenter : SymmetricModelingSolveService.ToPoint3d(LivePickPlane.Origin);
            DrawSymmetryPlane(e.Display, LivePickPlane, center, extent, _livePickPlaneMaterial, AxisLineColor);

            if (LivePickPoint1.IsValid && LivePickPoint2.IsValid)
            {
                e.Display.DrawLine(LivePickPoint1, LivePickPoint2, AxisLineColor, 2);
                e.Display.DrawPoint(LivePickPoint1, PointStyle.RoundControlPoint, 5, AxisLineColor);
                e.Display.DrawPoint(LivePickPoint2, PointStyle.RoundControlPoint, 5, AxisLineColor);
            }
            if (LivePickPoint3.IsValid)
            {
                e.Display.DrawPoint(LivePickPoint3, PointStyle.RoundControlPoint, 5, AxisLineColor);
            }
            return;
        }

        if (Output is null)
            return;

        if (ShowSymmetryPlane)
        {
            DrawSymmetryPlane(e.Display, Output.ResolvedPlane, Output.PlaneCenter, Output.PlaneHalfExtent, _planeMaterial, PlaneBorderColor);

            if (Parameters.HasAxisPoints)
            {
                Point3d a1 = SymmetricModelingSolveService.ToPoint3d(Parameters.AxisPoint1);
                Point3d a2 = SymmetricModelingSolveService.ToPoint3d(Parameters.AxisPoint2);
                e.Display.DrawLine(a1, a2, AxisLineColor, 2);
                e.Display.DrawPoint(a1, PointStyle.RoundSimple, 4, AxisLineColor);
                e.Display.DrawPoint(a2, PointStyle.RoundSimple, 4, AxisLineColor);
            }
        }

        foreach (var item in Output.Items)
        {
            if (!item.Success)
                continue;

            if (ShowOriginalGhost && !item.IsAlreadySymmetric)
                DrawOriginalGhost(e.Display, item);

            if (ShowControlHull)
                DrawControlHull(e.Display, item);
        }
    }

    protected override void DrawForeground(DrawEventArgs e)
    {
        if (HasLivePickPreview || Output is null)
            return;

        if (!TryGetMasterPillHitRect(e.Viewport, out RectangleF rect, out string labelText))
            return;

        Color bg = IsPillHovered
            ? Color.FromArgb(230, 50, 140, 210)
            : (Output.AllAlreadySymmetric
                ? Color.FromArgb(215, 38, 130, 88)
                : Color.FromArgb(215, 34, 42, 54));
        Color border = IsPillHovered ? Color.FromArgb(255, 135, 215, 255) : Color.FromArgb(210, 95, 185, 240);

        e.Display.Draw2dRectangle(Rectangle.Round(rect), border, 1, bg);
        e.Display.Draw2dText(
            labelText,
            Color.White,
            new Point2d(rect.Left + rect.Width * 0.5, rect.Top + rect.Height * 0.5),
            middleJustified: true,
            height: 11);
    }

    private static void DrawSymmetryPlane(
        DisplayPipeline display,
        SymmetryPlaneSpec spec,
        Point3d center,
        double halfExtent,
        DisplayMaterial material,
        Color borderColor)
    {
        Vec3 projCenter = spec.ProjectPoint(SymmetricModelingSolveService.ToVec3(center));
        Vec3 n = spec.UnitNormal();
        Vec3 x = spec.XAxis.UnitizeOrDefault(Vec3.XAxis);
        if (System.Math.Abs(Vec3.Dot(x, n)) > 0.95)
            x = Vec3.Cross(n, System.Math.Abs(n.Z) < 0.9 ? Vec3.ZAxis : Vec3.XAxis).UnitizeOrDefault(Vec3.XAxis);
        Vec3 y = Vec3.Cross(n, x).UnitizeOrDefault(Vec3.YAxis);

        Point3d c = SymmetricModelingSolveService.ToPoint3d(projCenter);
        Vector3d vx = new Vector3d(x.X, x.Y, x.Z) * halfExtent;
        Vector3d vy = new Vector3d(y.X, y.Y, y.Z) * halfExtent;

        Point3d p0 = c - vx - vy;
        Point3d p1 = c + vx - vy;
        Point3d p2 = c + vx + vy;
        Point3d p3 = c - vx + vy;

        using var mesh = new Mesh();
        mesh.Vertices.Add(p0);
        mesh.Vertices.Add(p1);
        mesh.Vertices.Add(p2);
        mesh.Vertices.Add(p3);
        mesh.Faces.AddFace(0, 1, 2, 3);
        mesh.Normals.ComputeNormals();
        display.DrawMeshShaded(mesh, material);

        display.DrawPolyline(new[] { p0, p1, p2, p3, p0 }, borderColor, 1);

        // Subtle 4x4 interior grid
        const int divisions = 4;
        for (int i = 1; i < divisions; i++)
        {
            double t = -1.0 + 2.0 * i / divisions;
            display.DrawLine(c + vx * t - vy, c + vx * t + vy, PlaneGridColor, 1);
            display.DrawLine(c - vx + vy * t, c + vx + vy * t, PlaneGridColor, 1);
        }
    }

    private static void DrawOriginalGhost(DisplayPipeline display, SymmetricSolvedItem item)
    {
        if (item.IsCurve && item.OriginalCurve is not null)
        {
            var pts = new Point3d[item.OriginalCurve.ControlPoints.Length];
            for (int i = 0; i < pts.Length; i++)
                pts[i] = SymmetricModelingSolveService.ToPoint3d(item.OriginalCurve.ControlPoints[i]);
            display.DrawDottedPolyline(pts, GhostWireColor, false);
        }
        else if (!item.IsCurve && item.OriginalSurface is not null)
        {
            var s = item.OriginalSurface;
            for (int i = 0; i < s.UCount; i++)
            {
                var row = new Point3d[s.VCount];
                for (int j = 0; j < s.VCount; j++)
                    row[j] = SymmetricModelingSolveService.ToPoint3d(s.ControlPoints[i, j]);
                display.DrawDottedPolyline(row, GhostWireColor, false);
            }
            for (int j = 0; j < s.VCount; j++)
            {
                var col = new Point3d[s.UCount];
                for (int i = 0; i < s.UCount; i++)
                    col[i] = SymmetricModelingSolveService.ToPoint3d(s.ControlPoints[i, j]);
                display.DrawDottedPolyline(col, GhostWireColor, false);
            }
        }
    }

    private void DrawControlHull(DisplayPipeline display, SymmetricSolvedItem item)
    {
        if (item.IsCurve && item.SolvedCurve is not null)
        {
            var cps = item.SolvedCurve.ControlPoints;
            int n = cps.Length;
            int half = n / 2;
            bool isOdd = (n & 1) == 1;

            for (int i = 0; i < n - 1; i++)
            {
                Color segColor = GetSideColor(i, n, Parameters.MasterSide);
                display.DrawLine(
                    SymmetricModelingSolveService.ToPoint3d(cps[i]),
                    SymmetricModelingSolveService.ToPoint3d(cps[i + 1]),
                    segColor, 1);
            }

            for (int i = 0; i < n; i++)
            {
                Color ptColor = (isOdd && i == half) ? CenterCvColor : GetSideColor(i, n, Parameters.MasterSide);
                display.DrawPoint(SymmetricModelingSolveService.ToPoint3d(cps[i]), PointStyle.RoundControlPoint, 4, ptColor);
            }
        }
        else if (!item.IsCurve && item.SolvedSurface is not null)
        {
            var s = item.SolvedSurface;
            int nu = s.UCount;
            int nv = s.VCount;
            bool alongU = item.ResolvedAxis == SymmetryAxisDirection.U;
            int symCount = alongU ? nu : nv;
            int half = symCount / 2;
            bool isOdd = (symCount & 1) == 1;

            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < nv; j++)
                {
                    int symIdx = alongU ? i : j;
                    Color c = (isOdd && symIdx == half) ? CenterCvColor : GetSideColor(symIdx, symCount, Parameters.MasterSide);
                    Point3d p = SymmetricModelingSolveService.ToPoint3d(s.ControlPoints[i, j]);

                    if (i + 1 < nu)
                        display.DrawLine(p, SymmetricModelingSolveService.ToPoint3d(s.ControlPoints[i + 1, j]), c, 1);
                    if (j + 1 < nv)
                        display.DrawLine(p, SymmetricModelingSolveService.ToPoint3d(s.ControlPoints[i, j + 1]), c, 1);

                    display.DrawPoint(p, PointStyle.RoundControlPoint, 3, c);
                }
            }
        }
    }

    private static Color GetSideColor(int index, int count, SymmetryMasterSide masterSide)
    {
        int half = count / 2;
        bool inStart = index < half;
        bool isMaster = masterSide == SymmetryMasterSide.Start ? inStart : !inStart;
        return isMaster ? MasterHullColor : SlaveHullColor;
    }
}
