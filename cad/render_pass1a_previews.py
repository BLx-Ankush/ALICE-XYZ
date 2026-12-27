"""High-resolution offscreen VTK renderer for ALICE Pass 1A v2 (Sculpted Companion Body).

Outputs directly into cad/exports/pass1a_v2_sculpted/:
  - standing_iso_front.png
  - standing_iso_rear.png
  - standing_side.png
  - standing_cutaway_internals.png
  - four_poses_sheet.png
"""
from __future__ import annotations

import json
from pathlib import Path

import vtk
from PIL import Image, ImageDraw

EXPORT_DIR = Path(r"D:\MODELS STORAGE\ALICE\cad\exports\pass1a_v2_sculpted")


def make_floor_actor(z: float = 0.0, half: float = 280.0) -> vtk.vtkActor:
    plane = vtk.vtkPlaneSource()
    plane.SetOrigin(-half, -half, z)
    plane.SetPoint1(half, -half, z)
    plane.SetPoint2(-half, half, z)
    plane.SetXResolution(12)
    plane.SetYResolution(12)
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(plane.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    prop = actor.GetProperty()
    prop.SetColor(0.89, 0.91, 0.94)
    prop.SetOpacity(0.50)
    prop.EdgeVisibilityOn()
    prop.SetEdgeColor(0.75, 0.79, 0.84)
    return actor


def load_stl_actors(stl_dir: Path, skip_names: set[str] | None = None) -> list[vtk.vtkActor]:
    skip = skip_names or set()
    colors = json.loads((stl_dir / "part_colors.json").read_text(encoding="utf-8"))
    actors = []
    for nm, info in sorted(colors.items()):
        if nm in skip:
            continue
        p = stl_dir / f"{nm}.stl"
        if not p.is_file():
            continue
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(p))
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputConnection(reader.GetOutputPort())
        normals.SetFeatureAngle(52.0)   # silky smooth shading across compound egg curves!
        normals.SplittingOn()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(normals.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        r, g, b, a = info["rgba"]
        prop = actor.GetProperty()
        prop.SetColor(r, g, b)
        prop.SetOpacity(a)
        ck = info.get("color_key", "")
        if "obsidian" in ck:
            prop.SetAmbient(0.18)
            prop.SetDiffuse(0.55)
            prop.SetSpecular(0.85)
            prop.SetSpecularPower(64.0)
        elif "amber" in ck:
            prop.SetAmbient(0.72)
            prop.SetDiffuse(0.65)
            prop.SetSpecular(0.45)
            prop.SetSpecularPower(35.0)
        elif "pearl" in ck:
            prop.SetAmbient(0.32)
            prop.SetDiffuse(0.72)
            prop.SetSpecular(0.34)
            prop.SetSpecularPower(30.0)
        else:
            prop.SetAmbient(0.26)
            prop.SetDiffuse(0.72)
            prop.SetSpecular(0.22)
            prop.SetSpecularPower(20.0)
        actors.append(actor)
    return actors


def render_view(stl_dir: Path, out_png: Path, cam_pos: tuple[float, float, float],
                focal: tuple[float, float, float] = (0.0, 0.0, 175.0),
                size: tuple[int, int] = (1280, 960),
                skip_names: set[str] | None = None,
                parallel: bool = False, parallel_scale: float = 215.0,
                show_floor: bool = True) -> Path:
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.95, 0.96, 0.98)
    ren.SetBackground2(0.83, 0.87, 0.92)
    ren.GradientBackgroundOn()
    ren.UseDepthPeelingOn()
    ren.SetMaximumNumberOfPeels(10)

    if show_floor:
        ren.AddActor(make_floor_actor(0.0))
    for act in load_stl_actors(stl_dir, skip_names=skip_names):
        ren.AddActor(act)

    # Studio 3-point softbox lighting
    for pos, col, inten in (
        ((520, -520, 680), (1.0, 0.98, 0.95), 0.92),
        ((-480, 480, 360), (0.82, 0.89, 1.0), 0.52),
        ((0, 520, 260),    (1.0, 1.0, 1.0),  0.34),
    ):
        light = vtk.vtkLight()
        light.SetPosition(*pos)
        light.SetFocalPoint(*focal)
        light.SetColor(*col)
        light.SetIntensity(inten)
        ren.AddLight(light)

    cam = ren.GetActiveCamera()
    cam.SetPosition(*cam_pos)
    cam.SetFocalPoint(*focal)
    cam.SetViewUp(0.0, 0.0, 1.0)
    if parallel:
        cam.ParallelProjectionOn()
        cam.SetParallelScale(parallel_scale)
    else:
        cam.SetViewAngle(30.0)
    ren.ResetCameraClippingRange()

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(4)
    win.SetSize(*size)
    win.AddRenderer(ren)
    win.Render()

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(out_png))
    writer.SetInputConnection(w2i.GetOutputPort())
    writer.Write()
    win.Finalize()
    return out_png


def make_contact_sheet(tiles: list[tuple[str, Path]], out_png: Path) -> None:
    imgs = [Image.open(p).convert("RGB") for _, p in tiles]
    tw, th = imgs[0].size
    sheet = Image.new("RGB", (tw * 2, th * 2), (255, 255, 255))
    draw = ImageDraw.Draw(sheet)
    for idx, ((label, _), im) in enumerate(zip(tiles, imgs)):
        gx, gy = (idx % 2) * tw, (idx // 2) * th
        sheet.paste(im, (gx, gy))
        draw.rectangle([gx + 14, gy + 14, gx + 20 + len(label) * 7 + 16, gy + 44], fill=(24, 28, 35))
        draw.text((gx + 24, gy + 23), label, fill=(242, 244, 247))
    sheet.save(out_png)


def main() -> None:
    EXPORT_DIR.mkdir(parents=True, exist_ok=True)
    stand_dir = EXPORT_DIR / "ALICE_Pass1A_v2_Standing_stl"
    park_dir = EXPORT_DIR / "ALICE_Pass1A_v2_Parked0W_stl"
    slope_dir = EXPORT_DIR / "ALICE_Pass1A_v2_SlopeMax_stl"
    fold_dir = EXPORT_DIR / "ALICE_Pass1A_v2_FoldCarry_stl"

    p_front = render_view(stand_dir, EXPORT_DIR / "standing_iso_front.png", (560, -520, 400), (0, 0, 175))
    p_rear = render_view(stand_dir, EXPORT_DIR / "standing_iso_rear.png", (-560, 460, 390), (0, 0, 185))
    p_side = render_view(stand_dir, EXPORT_DIR / "standing_side.png", (0, -760, 175), (0, 0, 175),
                         parallel=True, parallel_scale=210.0)
    p_cut = render_view(
        stand_dir, EXPORT_DIR / "standing_cutaway_internals.png", (-460, -370, 315), (0, 0, 210),
        skip_names={"torso_rear_service_shell", "torso_optical_band", "pelvis_battery_door",
                    "wheel_R_wheel", "wheel_R_fender", "wheel_R_body", "knee_pitch_R_shield"},
    )

    t1 = render_view(stand_dir, EXPORT_DIR / "_tile_stand.png", (540, -500, 340), (0, 0, 170), size=(900, 675))
    t2 = render_view(park_dir, EXPORT_DIR / "_tile_park.png", (540, -490, 270), (20, 0, 130), size=(900, 675))
    t3 = render_view(slope_dir, EXPORT_DIR / "_tile_slope.png", (760, -250, 310), (0, 0, 155), size=(900, 675))
    t4 = render_view(fold_dir, EXPORT_DIR / "_tile_fold.png", (460, -430, 280), (0, 0, 105), size=(900, 675))
    make_contact_sheet([
        ("1. Standing Roam (kickstand tucked, ~351 mm collar)", t1),
        ("2. Parked 0-Watt (kickstand deployed, 4-pt support)", t2),
        ("3. Max Slope Leveling (L -60 / R +40 mm)", t3),
        ("4. Fold-to-Carry (147 mm collapse, ~204 mm collar)", t4),
    ], EXPORT_DIR / "four_poses_sheet.png")
    print(f"[Render Pass 1A v2] Wrote renders to {EXPORT_DIR}", flush=True)
    for p in (p_front, p_rear, p_side, p_cut, EXPORT_DIR / "four_poses_sheet.png"):
        print(" ", p, p.stat().st_size, "bytes", flush=True)


if __name__ == "__main__":
    main()
