"""High-resolution offscreen VTK renderer for ALICE v1.1 Pass 1B Part 1 (15-DOF Body + Floating Head).

Outputs into cad/exports/pass1b_part1_head/:
  - hero_front_3quarter.png
  - hero_rear_3quarter.png
  - hero_side_profile.png
  - stewart_neck_closeup.png
  - stewart_heim_joint_macro.png
  - floating_head_4poses_sheet.png
"""
from __future__ import annotations

from functools import lru_cache
import json
from pathlib import Path

import vtk
from PIL import Image, ImageDraw, ImageFont

EXPORT_DIR = Path(r"D:\MODELS STORAGE\ALICE\cad\exports\pass1b_part1_head")


def make_floor_actor(z: float = 0.0, half: float = 300.0) -> vtk.vtkActor:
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


@lru_cache(maxsize=2)
def load_stl_actors(stl_dir: Path, skip_names: frozenset[str] = frozenset()) -> list[vtk.vtkActor]:

    scene = stl_dir / "scene.json"
    colors = json.loads((scene if scene.exists() else stl_dir / "part_colors.json").read_text(encoding="utf-8"))
    actors = []
    for nm, info in sorted(colors.items()):
        if nm in skip_names:
            continue
        p = stl_dir.parents[1] / info["path"] if "path" in info else stl_dir / f"{nm}.stl"
        if not p.is_file():
            raise FileNotFoundError(p)
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(p))
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputConnection(reader.GetOutputPort())
        normals.SetFeatureAngle(52.0)
        normals.SplittingOn()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(normals.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        if "transform" in info:
            matrix = vtk.vtkMatrix4x4()
            matrix.DeepCopy(sum(info["transform"], []))
            actor.SetUserMatrix(matrix)
        r, g, b, a = info["rgba"]
        prop = actor.GetProperty()
        prop.SetColor(r, g, b)
        prop.SetOpacity(a)
        ck = info.get("color_key", "")
        if nm.startswith("stewart_") and ("_nut_" in nm or "_stud" in nm or "_pin" in nm):
            prop.SetAmbient(.21)
            prop.SetDiffuse(.52)
            prop.SetSpecular(.68)
            prop.SetSpecularPower(38)
        elif "obsidian" in ck:
            prop.SetAmbient(0.18); prop.SetDiffuse(0.55); prop.SetSpecular(0.90); prop.SetSpecularPower(72.0)
        elif "cyan" in ck or "amber" in ck:
            prop.SetAmbient(0.82); prop.SetDiffuse(0.70); prop.SetSpecular(0.55); prop.SetSpecularPower(40.0)
        elif "silver" in ck or "horn" in ck or "steel" in ck:
            prop.SetAmbient(0.32); prop.SetDiffuse(0.68); prop.SetSpecular(0.82); prop.SetSpecularPower(56.0)
        elif "pearl" in ck:
            prop.SetAmbient(0.32); prop.SetDiffuse(0.72); prop.SetSpecular(0.34); prop.SetSpecularPower(30.0)
        else:
            prop.SetAmbient(0.26); prop.SetDiffuse(0.72); prop.SetSpecular(0.24); prop.SetSpecularPower(22.0)
        actors.append(actor)
    return actors


def render_view(stl_dir: Path, out_png: Path, cam_pos: tuple[float, float, float],
                focal: tuple[float, float, float] = (0.0, 0.0, 260.0),
                size: tuple[int, int] = (1280, 960),
                parallel: bool = False, parallel_scale: float = 290.0,
                show_floor: bool = True, extra_actors=()) -> Path:
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.95, 0.96, 0.98)
    ren.SetBackground2(0.82, 0.86, 0.92)
    ren.GradientBackgroundOn()
    ren.UseDepthPeelingOn()
    if not show_floor:
        ren.UseFXAAOn()
    ren.SetMaximumNumberOfPeels(10)
    if show_floor:
        ren.AddActor(make_floor_actor(0.0))
    for act in load_stl_actors(stl_dir):
        ren.AddActor(act)
    for act in extra_actors:
        ren.AddActor(act)
    for pos, col, inten in (
        ((620, -600, 820), (1.0, 0.98, 0.95), 0.95),
        ((-580, 560, 480), (0.82, 0.89, 1.0), 0.55),
        ((0, 580, 320),    (1.0, 1.0, 1.0),  0.35),
    ):
        light = vtk.vtkLight()
        light.SetPosition(*pos)
        light.SetFocalPoint(*focal)
        light.SetColor(*col)
        light.SetIntensity(inten)
        ren.AddLight(light)
    if not show_floor:
        fill = vtk.vtkLight()
        fill.SetPosition(180, -380, 145)
        fill.SetFocalPoint(*focal)
        fill.SetColor(.85, .92, 1.)
        fill.SetIntensity(.32)
        ren.AddLight(fill)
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


def make_sheet(tiles: list[tuple[str, Path]], out_png: Path) -> None:
    imgs = [Image.open(p).convert("RGB") for _, p in tiles]
    tw, th = imgs[0].size
    sheet = Image.new("RGB", (tw * 2, th * 2), (255, 255, 255))
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.truetype("segoeui.ttf", 16)
    for idx, ((label, _), im) in enumerate(zip(tiles, imgs)):
        gx, gy = (idx % 2) * tw, (idx // 2) * th
        sheet.paste(im, (gx, gy))
        draw.rectangle([gx + 14, gy + 14, gx + 38 + draw.textlength(label, font=font), gy + 50], fill=(20, 24, 32))
        draw.text((gx + 26, gy + 20), label, font=font, fill=(242, 244, 247))
    sheet.save(out_png)


def joint_macro(neut, lift):
    # Leg 6 is clear of the collar lip in high lift. Both views include the
    # actual neighboring hardware, using parallel projection at equal scale.
    views = [
        ("Upper lug", "Neutral", neut, (58, -165, 358), (36.9, -9.2, 386.0)),
        ("Lower horn", "High lift", lift, (202, 16, 383), (43.2, -18.8, 362.5)),
    ]
    sheet = Image.new("RGB", (1804, 842), (25, 31, 39))
    draw = ImageDraw.Draw(sheet)
    title = ImageFont.truetype("segoeuib.ttf", 26)
    caption = ImageFont.truetype("segoeui.ttf", 22)
    for i, (label, pose, source, camera, target) in enumerate(views):
        tile = EXPORT_DIR / f"_tile_joint_{i}.png"
        render_view(source, tile, camera, target, size=(900, 768), parallel=True,
                    parallel_scale=8.8, show_floor=False)
        x = 904*i
        with Image.open(tile) as im:
            sheet.paste(im, (x, 0))
        draw.text((x+28, 787), label, font=title, fill="#F2F4F7")
        draw.text((x+870, 792), pose, font=caption, fill="#B8CDDF", anchor="ra")
    out = EXPORT_DIR / "stewart_heim_joint_macro.png"
    sheet.save(out)
    return out


def main() -> None:
    EXPORT_DIR.mkdir(parents=True, exist_ok=True)
    neut = EXPORT_DIR / "ALICE_1B1_Neutral_stl"
    lift = EXPORT_DIR / "ALICE_1B1_ExcitedLift_stl"
    tilt = EXPORT_DIR / "ALICE_1B1_CuriousTilt_stl"
    fold = EXPORT_DIR / "ALICE_1B1_FoldCarry_stl"

    p_f = render_view(neut, EXPORT_DIR / "hero_front_3quarter.png", (860, -770, 560), (0, 0, 265))
    p_r = render_view(neut, EXPORT_DIR / "hero_rear_3quarter.png", (-860, 710, 540), (0, 0, 265))
    p_s = render_view(neut, EXPORT_DIR / "hero_side_profile.png", (0, -1120, 265), (0, 0, 265),
                      parallel=True, parallel_scale=310.0)
    p_n = render_view(neut, EXPORT_DIR / "stewart_neck_closeup.png", (146, -187, 387), (0, 0, 369), size=(1600, 1050),
                      show_floor=False)

    macro = joint_macro(neut, lift)
    t1 = render_view(neut, EXPORT_DIR / "_tile_neutral.png", (840, -750, 520), (0, 0, 260), size=(900, 675))
    t2 = render_view(lift, EXPORT_DIR / "_tile_lift.png",    (840, -750, 545), (0, 0, 275), size=(900, 675))
    t3 = render_view(tilt, EXPORT_DIR / "_tile_tilt.png",    (830, -740, 540), (0, 0, 275), size=(900, 675))
    t4 = render_view(fold, EXPORT_DIR / "_tile_fold.png",    (620, -560, 360), (0, 0, 165), size=(900, 675))
    make_sheet([
        ("Neutral    /    530 mm standing", t1),
        ("High lift    /    +14 mm heave, −6° pitch", t2),
        ("Curious    /    +18° roll, +8° pitch, +22° yaw", t3),
        ("Fold to carry    /    339 mm folded", t4),
    ], EXPORT_DIR / "floating_head_4poses_sheet.png")
    print(f"[Render 1B-P1] Wrote renders to {EXPORT_DIR}", flush=True)
    for p in (p_f, p_r, p_s, p_n, macro, EXPORT_DIR / "floating_head_4poses_sheet.png"):
        print(" ", p, p.stat().st_size, "bytes", flush=True)


if __name__ == "__main__":
    main()


