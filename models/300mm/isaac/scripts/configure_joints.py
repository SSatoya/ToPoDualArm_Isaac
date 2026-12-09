#!/usr/bin/env python3
"""
ToPoDualArm の USD ファイルに全関節の Drive / PhysX パラメータを一括設定するスクリプト。

# コンテナ内：
# 1. まず --dry-run で対象関節が 20 軸すべてマッチするか確認
/isaac-sim/python.sh /workspace/ToPoDualArm_Isaac/models/300mm/isaac/scripts/configure_joints.py \
    /workspace/ToPoDualArm_Isaac/models/300mm/isaac/robot_with_pan_tilt/robot_with_pan_tilt.usda \
    --dry-run

# 2. 20 軸出ていれば --dry-run を外して保存
/isaac-sim/python.sh /workspace/ToPoDualArm_Isaac/models/300mm/isaac/scripts/configure_joints.py \
    /workspace/ToPoDualArm_Isaac/models/300mm/isaac/robot_with_pan_tilt/robot_with_pan_tilt.usda

"""

#!/usr/bin/env python3
"""ToPoDualArm の USD ファイルに全関節の Drive / PhysX パラメータを一括設定するスクリプト。"""

import argparse
import math
import re
import sys
from pathlib import Path

# ==============================================================================
# 関節グループごとの設定値（USD の回転関節は deg 基準、トルクは N·m、Armature は kg·m^2）
# 微調整したい場合はここの数値を変えて再実行してください
# ==============================================================================
JOINT_RULES = [
    # 肩・上腕 (XM540-W270: 28 rpm = 2.932 rad/s = 168.0 deg/s)
    {
        "name": "arm_xm540",
        "pattern": r"^[LR]_joint[1-3]$",
        "stiffness": 1.8,        # N·m/deg (rad 換算で約 103)
        "damping": 0.10,         # N·m·s/deg (rad 換算で約 5.7)
        "max_force": 6.0,        # N·m (自重で垂れる場合は 10.0 まで上げ可)
        "armature": 0.060247,    # xm540_mode3_m4.json の実機同定値
        "max_vel_rad_s": 2.932153,
    },
    # 肘・手首 (XM430-W350: 43 rpm = 4.503 rad/s = 258.0 deg/s)
    {
        "name": "arm_xm430",
        "pattern": r"^[LR]_joint[4-7]$",
        "stiffness": 0.7,        # N·m/deg (rad 換算で約 40)
        "damping": 0.035,        # N·m·s/deg (rad 換算で約 2.0)
        "max_force": 4.1,        # N·m
        "armature": 0.007930,    # xm430_mode3_m4.json の実機同定値
        "max_vel_rad_s": 4.502949,
    },
    # グリッパー (XM430-W350, follower.yaml の current_cap=0.5A 相当)
    {
        "name": "gripper_xm430",
        "pattern": r"^[LR]_gripper_(joint|mimic)$",
        "stiffness": 0.3,        # N·m/deg (rad 換算で約 17)
        "damping": 0.02,         # N·m·s/deg (rad 換算で約 1.15)
        "max_force": 1.35,       # N·m (kt=2.681 * 0.5A)
        "armature": 0.007930,
        "max_vel_rad_s": 4.502949,
    },
    # 首 パン・チルト (XM430-W350)
    {
        "name": "neck_xm430",
        "pattern": r"^neck_(pan|tilt)_joint$",
        "stiffness": 0.5,        # N·m/deg (rad 換算で約 29)
        "damping": 0.03,         # N·m·s/deg (rad 換算で約 1.7)
        "max_force": 3.0,        # N·m
        "armature": 0.007930,
        "max_vel_rad_s": 4.502949,
    },
]


def match_rule(joint_name: str):
    for rule in JOINT_RULES:
        if re.match(rule["pattern"], joint_name):
            return rule
    return None


def configure_joints(usd_path: Path, output_path: Path | None, dry_run: bool) -> None:
    from pxr import PhysxSchema, Usd, UsdPhysics

    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        print(f"[ERROR] Failed to open USD stage: {usd_path}", file=sys.stderr)
        sys.exit(1)

    # Physics VariantSet がある場合は physx (なければ physics) を自動選択
    default_prim = stage.GetDefaultPrim()
    if default_prim and default_prim.IsValid():
        vsets = default_prim.GetVariantSets()
        if vsets.HasVariantSet("Physics"):
            vset = vsets.GetVariantSet("Physics")
            available = vset.GetVariantNames()
            for candidate in ("physx", "physics"):
                if candidate in available:
                    vset.SetVariantSelection(candidate)
                    if any(p.IsA(UsdPhysics.RevoluteJoint) for p in stage.Traverse()):
                        print(f"[INFO] Selected Physics variant: '{candidate}'")
                        break

    updated = []
    unmatched = []

    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue

        joint_name = prim.GetName()
        rule = match_rule(joint_name)
        if rule is None:
            unmatched.append(str(prim.GetPath()))
            continue

        max_vel_deg_s = math.degrees(rule["max_vel_rad_s"])

        if not dry_run:
            # 1. Angular Drive (Stiffness / Damping / Max Force / Force mode)
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateTypeAttr().Set("force")
            drive.CreateStiffnessAttr().Set(float(rule["stiffness"]))
            drive.CreateDampingAttr().Set(float(rule["damping"]))
            drive.CreateMaxForceAttr().Set(float(rule["max_force"]))

            # 2. PhysX Joint (Armature / Max Joint Velocity)
            physx_joint = PhysxSchema.PhysxJointAPI.Apply(prim)
            physx_joint.CreateArmatureAttr().Set(float(rule["armature"]))
            physx_joint.CreateMaxJointVelocityAttr().Set(float(max_vel_deg_s))

        updated.append((joint_name, rule["name"], rule, max_vel_deg_s))

    # 結果の表示
    print(f"\n{'Joint':<22} {'Group':<15} {'Stiff':>7} {'Damp':>7} {'MaxF':>6} {'Armature':>10} {'MaxVel(deg/s)':>14}")
    print("-" * 88)
    for joint_name, group, r, max_vel_deg_s in sorted(updated, key=lambda x: x[0]):
        print(
            f"{joint_name:<22} {group:<15} "
            f"{r['stiffness']:>7.2f} {r['damping']:>7.3f} {r['max_force']:>6.2f} "
            f"{r['armature']:>10.6f} {max_vel_deg_s:>14.1f}"
        )

    print(f"\n[INFO] Configured {len(updated)} revolute joints.")
    if unmatched:
        print("[WARN] Unmatched revolute joints:")
        for p in unmatched:
            print(f"  - {p}")

    if dry_run:
        print("[INFO] Dry-run mode: no changes saved.")
        return

    if output_path is None or output_path.resolve() == usd_path.resolve():
        stage.GetRootLayer().Save()
        print(f"[INFO] Saved in-place: {usd_path}")
    else:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        stage.GetRootLayer().Export(str(output_path))
        print(f"[INFO] Exported to: {output_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Configure ToPoDualArm joint drives in a USD file.")
    parser.add_argument("usd_path", type=Path, help="入力 USD ファイルのパス")
    parser.add_argument("-o", "--output", type=Path, default=None, help="別名で保存する場合の出力パス（省略時は上書き保存）")
    parser.add_argument("--dry-run", action="store_true", help="保存せず対象関節と設定値だけ確認")
    args = parser.parse_args()

    if not args.usd_path.exists():
        print(f"[ERROR] File not found: {args.usd_path}", file=sys.stderr)
        sys.exit(1)

    from isaacsim import SimulationApp

    simulation_app = SimulationApp({"headless": True})
    try:
        configure_joints(args.usd_path, args.output, args.dry_run)
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()