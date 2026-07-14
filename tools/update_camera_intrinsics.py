#!/usr/bin/env python3
"""根据匿名配置引用的标定板与图像重估相机内参，可选择写回 YAML。"""

from __future__ import annotations

import argparse
import itertools
import math
import re
import shutil
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml


IMAGE_PATTERNS = ("*.bmp", "*.jpg", "*.jpeg", "*.png")


@dataclass
class CameraModel:
    name: str
    path: Path
    model: str
    matrix: np.ndarray
    distortion: np.ndarray


@dataclass
class MarkerModel:
    dictionary_name: str
    tag_id: int
    corners_board: np.ndarray


@dataclass
class BoardModel:
    key: str
    path: Path
    min_detected: int
    markers: list[MarkerModel]


@dataclass
class MarkerDetection:
    dictionary_name: str
    tag_id: int
    corners: np.ndarray


@dataclass
class BoardObservation:
    image_path: Path
    board_key: str
    object_points: np.ndarray
    image_points: np.ndarray
    tag_count: int
    corner_permutation: tuple[int, int, int, int]
    pose_rmse_px: float


@dataclass
class CameraResult:
    camera: CameraModel
    rms: float
    matrix: np.ndarray
    distortion: np.ndarray
    observations: list[BoardObservation]
    board_count: int
    image_count: int


@dataclass
class RunConfig:
    repo_root: Path
    config_root: Path
    main_config: Path
    main_cfg: dict
    vehicle_cfg: dict
    vehicle: str
    batch: str
    unit_scale: float


def parse_args() -> argparse.Namespace:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(
        description="根据相机配置引用的全部标定板和现有内参重估相机内参，可选择写回相机 YAML。"
    )
    parser.add_argument("--main-config", type=Path, default=repo_root / "examples" / "config" / "vehicle_alpha.yaml")
    parser.add_argument("--camera-config", type=Path, action="append", default=[])
    parser.add_argument("--image-root", type=Path, default=None)
    parser.add_argument("--image-limit", type=int, default=0, help="每个相机最多使用的图片数；默认 1，0 表示全部使用")
    parser.add_argument("--min-tags", type=int, default=0, help="每个板观测至少使用的 tag 数；0 表示使用 board YAML 的 min_detected")
    parser.add_argument("--min-corners", type=int, default=0, help="每个板观测至少使用的角点数；0 表示按 min-tags 自动推导")
    parser.add_argument("--min-views", type=int, default=1, help="每个相机至少需要的有效板观测数")
    parser.add_argument("--max-pose-rmse", type=float, default=0.0, help="单个板观测的 PnP 预检 RMSE 上限；0 表示不过滤，默认不过滤以使用相机配置中的全部标定板")
    parser.add_argument("--fix-aspect-ratio", action="store_true")
    parser.add_argument("--fix-principal-point", action="store_true")
    parser.add_argument("--fix-distortion", action="store_true", help="只更新 fx/fy/cx/cy，不更新畸变系数")
    parser.add_argument("--allow-rational", action="store_true", help="pinhole 模型同时优化 k4/k5/k6")
    parser.add_argument("--use-current-distortion", action="store_true", help="使用配置中的畸变作为优化初值；默认从零畸变开始，避免错误旧内参影响收敛")
    parser.add_argument("--use-current-distortion-for-corner-selection", action="store_true", help="选择角点顺序时使用配置畸变；默认使用零畸变，避免错误旧畸变选错顺序")
    parser.add_argument("--write", action="store_true", help="写回相机 YAML；不传时仅打印 dry-run 结果")
    parser.add_argument("--no-backup", action="store_true", help="写回时不生成 .bak 备份")
    return parser.parse_args()


def read_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as file:
        data = yaml.safe_load(file)
    if data is None:
        raise ValueError(f"YAML 为空: {path}")
    if not isinstance(data, dict):
        raise ValueError(f"YAML 顶层不是 map: {path}")
    return data


def resolve_run_config(main_config: Path) -> RunConfig:
    main_config = main_config.resolve()
    repo_root = Path(__file__).resolve().parents[1]
    config_root = main_config.parent
    main_cfg = read_yaml(main_config)
    vehicle = str(main_cfg.get("vehicle", "")).strip()
    batch = str(main_cfg.get("batch", "")).strip()
    if not vehicle:
        raise ValueError("主配置缺少 vehicle")
    if not batch:
        raise ValueError("主配置缺少 batch")

    vehicle_cfg_path = config_root / "vehicle" / f"{vehicle}.yaml"
    vehicle_cfg = read_yaml(vehicle_cfg_path)
    unit = str(main_cfg.get("calibration_system", {}).get("unit", "mm")).lower()
    unit_scale = {"m": 1.0, "meter": 1.0, "meters": 1.0, "cm": 0.01, "mm": 0.001}.get(unit, 0.001)
    return RunConfig(
        repo_root=repo_root,
        config_root=config_root,
        main_config=main_config,
        main_cfg=main_cfg,
        vehicle_cfg=vehicle_cfg,
        vehicle=vehicle,
        batch=batch,
        unit_scale=unit_scale,
    )


def resolve_camera_config_paths(args: argparse.Namespace, cfg: RunConfig) -> list[Path]:
    if args.camera_config:
        return [path.resolve() for path in args.camera_config]

    camera_names = cfg.vehicle_cfg.get("sensor", {}).get("camera", [])
    if not camera_names:
        raise ValueError("车型配置中没有 sensor.camera")

    paths: list[Path] = []
    for camera_name in camera_names:
        path = cfg.config_root / "camera" / cfg.vehicle / f"{camera_name}.yaml"
        if not path.exists():
            legacy_path = cfg.config_root / "camera" / f"{camera_name}.yaml"
            if legacy_path.exists():
                path = legacy_path
        if not path.exists():
            raise FileNotFoundError(f"未找到相机配置: {camera_name}")
        paths.append(path)
    return paths


def parse_vector3(node: object) -> np.ndarray:
    if not isinstance(node, list):
        raise ValueError(f"期望三维向量列表，实际为: {node!r}")
    if len(node) == 1 and isinstance(node[0], list):
        return parse_vector3(node[0])
    if len(node) != 3:
        raise ValueError(f"三维向量元素数量错误: {node!r}")
    return np.asarray([float(node[0]), float(node[1]), float(node[2])], dtype=np.float64)


def load_camera_model(path: Path) -> CameraModel:
    data = read_yaml(path)
    intrinsics = data.get("intrinsics", {})
    camera_matrix = intrinsics.get("camera_matrix", {})
    distort = intrinsics.get("distort_coeffs", {})
    model = str(intrinsics.get("model", "")).lower()
    if model not in {"pinhole", "fisheye"}:
        raise ValueError(f"不支持的相机模型: {path} model={model}")

    matrix = np.array(
        [
            [float(camera_matrix["fx"]), 0.0, float(camera_matrix["cx"])],
            [0.0, float(camera_matrix["fy"]), float(camera_matrix["cy"])],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    if model == "fisheye":
        distortion = np.array(
            [float(distort.get("k1", 0.0)), float(distort.get("k2", 0.0)), float(distort.get("k3", 0.0)), float(distort.get("k4", 0.0))],
            dtype=np.float64,
        ).reshape(-1, 1)
    else:
        distortion = np.array(
            [
                float(distort.get("k1", 0.0)),
                float(distort.get("k2", 0.0)),
                float(distort.get("p1", 0.0)),
                float(distort.get("p2", 0.0)),
                float(distort.get("k3", 0.0)),
                float(distort.get("k4", 0.0)),
                float(distort.get("k5", 0.0)),
                float(distort.get("k6", 0.0)),
            ],
            dtype=np.float64,
        ).reshape(-1, 1)
    return CameraModel(path.stem, path, model, matrix, distortion)


def find_board_file(config_root: Path, target: str, board_name: str) -> Path:
    board_path = config_root / "board" / target / f"{board_name}.yaml"
    if not board_path.exists():
        raise FileNotFoundError(f"未找到标定板配置: {target}/{board_name}")
    return board_path


def resolve_legacy_board_targets(config_root: Path, enabled_targets: list[str], board_name: str) -> list[str]:
    targets = enabled_targets or [path.name for path in (config_root / "board").iterdir() if path.is_dir()]
    matched = [target for target in targets if (config_root / "board" / target / f"{board_name}.yaml").exists()]
    if not matched:
        raise FileNotFoundError(f"未在当前配置目录的 board 子目录找到标定板: {board_name}")
    return matched


def resolve_camera_board_keys(camera_config_path: Path, cfg: RunConfig) -> list[tuple[str, Path]]:
    camera_cfg = read_yaml(camera_config_path)
    board_node = camera_cfg.get("board")
    if board_node is None:
        raise ValueError(f"相机配置缺少 board: {camera_config_path}")

    enabled_targets = [str(item) for item in cfg.vehicle_cfg.get("calibration", {}).get("target", [])]
    board_keys: list[tuple[str, Path]] = []
    seen: set[str] = set()

    if isinstance(board_node, dict):
        for target, boards in board_node.items():
            if not isinstance(boards, list):
                continue
            for board_name in boards:
                key = f"{target}/{board_name}"
                if key in seen:
                    continue
                seen.add(key)
                board_keys.append((key, find_board_file(cfg.config_root, str(target), str(board_name))))
    elif isinstance(board_node, list):
        for board_name in board_node:
            for target in resolve_legacy_board_targets(cfg.config_root, enabled_targets, str(board_name)):
                key = f"{target}/{board_name}"
                if key in seen:
                    continue
                seen.add(key)
                board_keys.append((key, find_board_file(cfg.config_root, target, str(board_name))))
    else:
        raise ValueError(f"相机配置 board 必须是 list 或 map: {camera_config_path}")

    if not board_keys:
        raise ValueError(f"相机配置没有可用标定板: {camera_config_path}")
    return board_keys


def load_board_model(key: str, path: Path, unit_scale: float) -> BoardModel:
    board_cfg = read_yaml(path)
    markers_out: list[MarkerModel] = []
    min_detected_values: list[int] = []

    for target in board_cfg.get("targets", []):
        markers = target.get("markers", {})
        dictionary_name = str(markers.get("dictionary", "")).strip()
        if not dictionary_name:
            continue
        min_detected = int(markers.get("min_detected", 1) or 1)
        min_detected_values.append(min_detected)

        for item in markers.get("layout", []):
            raw_id = item.get("id")
            if raw_id is None:
                continue
            corners_raw = item.get("corners_pose", {}).get("board_position", [])
            if not corners_raw:
                continue
            corners = np.asarray([parse_vector3(point) * unit_scale for point in corners_raw], dtype=np.float32)
            if corners.shape != (4, 3):
                raise ValueError(f"{path} tag={raw_id} board_position 角点数量不是 4")
            markers_out.append(MarkerModel(dictionary_name=dictionary_name, tag_id=int(raw_id), corners_board=corners))

    if not markers_out:
        raise ValueError(f"未从标定板读取到有效 AprilTag: {path}")
    return BoardModel(key=key, path=path, min_detected=max(min_detected_values or [1]), markers=markers_out)


def resolve_image_paths(args: argparse.Namespace, cfg: RunConfig, camera_name: str) -> list[Path]:
    if args.image_root is not None:
        image_dir = args.image_root / camera_name
    else:
        data_root = Path(str(cfg.main_cfg.get("data_root", "data")))
        if not data_root.is_absolute():
            data_root = cfg.repo_root / data_root
        image_dir = data_root / cfg.vehicle / cfg.batch / "images" / camera_name

    paths: list[Path] = []
    for pattern in IMAGE_PATTERNS:
        paths.extend(sorted(image_dir.glob(pattern)))
    paths = sorted(set(paths))
    if args.image_limit > 0:
        paths = paths[: args.image_limit]
    if not paths:
        raise FileNotFoundError(f"未找到图片: {image_dir}")
    return paths


def resolve_dictionary_id(dictionary_name: str) -> int:
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("cv2.aruco 不可用，请安装 opencv-contrib-python")
    dictionary_id = getattr(cv2.aruco, dictionary_name, None)
    if dictionary_id is None:
        raise ValueError(f"OpenCV 不支持的 AprilTag 字典: {dictionary_name}")
    return int(dictionary_id)


def make_detector_params() -> object:
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


def detect_with_dictionary(image_gray: np.ndarray, dictionary_name: str) -> list[MarkerDetection]:
    dictionary = cv2.aruco.getPredefinedDictionary(resolve_dictionary_id(dictionary_name))
    params = make_detector_params()
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        corners_list, ids, _ = detector.detectMarkers(image_gray)
    else:
        corners_list, ids, _ = cv2.aruco.detectMarkers(image_gray, dictionary, parameters=params)

    if ids is None:
        return []

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    detections: list[MarkerDetection] = []
    for tag_id, corners in zip(ids.reshape(-1), corners_list):
        refined = cv2.cornerSubPix(
            image_gray,
            corners.astype(np.float32).reshape(-1, 1, 2),
            (5, 5),
            (-1, -1),
            criteria,
        ).reshape(4, 2)
        detections.append(MarkerDetection(dictionary_name=dictionary_name, tag_id=int(tag_id), corners=refined.astype(np.float32)))
    return detections


def detect_image(image_path: Path, dictionary_names: set[str]) -> tuple[tuple[int, int], dict[tuple[str, int], MarkerDetection]]:
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f"无法读取图片: {image_path}")

    detections: dict[tuple[str, int], MarkerDetection] = {}
    for dictionary_name in sorted(dictionary_names):
        for detection in detect_with_dictionary(image, dictionary_name):
            detections.setdefault((detection.dictionary_name, detection.tag_id), detection)
    return (image.shape[1], image.shape[0]), detections


def build_points_for_board(
    board: BoardModel,
    detections: dict[tuple[str, int], MarkerDetection],
    corner_permutation: tuple[int, int, int, int],
) -> tuple[np.ndarray, np.ndarray, int]:
    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    tag_count = 0

    for marker in board.markers:
        detection = detections.get((marker.dictionary_name, marker.tag_id))
        if detection is None:
            continue
        object_points.extend(marker.corners_board)
        image_points.extend(detection.corners[list(corner_permutation)])
        tag_count += 1

    if not object_points:
        return np.empty((0, 3), dtype=np.float32), np.empty((0, 2), dtype=np.float32), 0
    return np.asarray(object_points, dtype=np.float32), np.asarray(image_points, dtype=np.float32), tag_count


def undistort_to_normalized(image_points: np.ndarray, camera: CameraModel) -> np.ndarray:
    points = image_points.astype(np.float64).reshape(-1, 1, 2)
    if camera.model == "fisheye":
        return cv2.fisheye.undistortPoints(points, camera.matrix, camera.distortion).reshape(-1, 2)
    distortion = camera.distortion.reshape(-1, 1)
    return cv2.undistortPoints(points, camera.matrix, distortion).reshape(-1, 2)


def pose_rmse_px(object_points: np.ndarray, image_points: np.ndarray, camera: CameraModel) -> tuple[bool, float]:
    if len(object_points) < 4:
        return False, math.inf

    norm_points = undistort_to_normalized(image_points, camera).astype(np.float64)
    identity = np.eye(3, dtype=np.float64)
    zero_dist = np.zeros((4, 1), dtype=np.float64)

    ok, rvec, tvec = cv2.solvePnP(object_points.astype(np.float64), norm_points, identity, zero_dist, flags=cv2.SOLVEPNP_EPNP)
    if ok:
        ok, rvec, tvec = cv2.solvePnP(
            object_points.astype(np.float64),
            norm_points,
            identity,
            zero_dist,
            rvec,
            tvec,
            True,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
    if not ok:
        ok, rvec, tvec = cv2.solvePnP(object_points.astype(np.float64), norm_points, identity, zero_dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return False, math.inf

    projected, _ = cv2.projectPoints(object_points.astype(np.float64), rvec, tvec, identity, zero_dist)
    residuals = np.linalg.norm(projected.reshape(-1, 2) - norm_points, axis=1)
    avg_focal = 0.5 * (camera.matrix[0, 0] + camera.matrix[1, 1])
    return True, float(np.sqrt(np.mean(residuals ** 2)) * avg_focal)


def select_corner_permutation(
    board: BoardModel,
    detections: dict[tuple[str, int], MarkerDetection],
    camera: CameraModel,
    required_tags: int,
    required_corners: int,
) -> tuple[tuple[int, int, int, int], float] | None:
    best_permutation: tuple[int, int, int, int] | None = None
    best_rmse = math.inf

    for permutation in itertools.permutations(range(4)):
        object_points, image_points, tag_count = build_points_for_board(board, detections, permutation)
        if tag_count < required_tags or len(object_points) < required_corners:
            continue
        ok, rmse = pose_rmse_px(object_points, image_points, camera)
        if ok and rmse < best_rmse:
            best_permutation = permutation
            best_rmse = rmse

    if best_permutation is None:
        return None
    return best_permutation, best_rmse


def collect_observations(
    args: argparse.Namespace,
    cfg: RunConfig,
    camera: CameraModel,
    boards: list[BoardModel],
) -> tuple[tuple[int, int], list[BoardObservation], int]:
    image_paths = resolve_image_paths(args, cfg, camera.name)
    dictionary_names = {marker.dictionary_name for board in boards for marker in board.markers}
    image_size: tuple[int, int] | None = None
    observations: list[BoardObservation] = []
    selection_camera = camera
    if not args.use_current_distortion_for_corner_selection:
        selection_camera = CameraModel(camera.name, camera.path, camera.model, camera.matrix, np.zeros_like(camera.distortion))

    for image_path in image_paths:
        current_size, detections = detect_image(image_path, dictionary_names)
        if image_size is None:
            image_size = current_size
        elif image_size != current_size:
            raise ValueError(f"图片尺寸不一致: {image_path} {current_size} != {image_size}")

        for board in boards:
            required_tags = args.min_tags if args.min_tags > 0 else board.min_detected
            required_corners = args.min_corners if args.min_corners > 0 else required_tags * 4
            selected = select_corner_permutation(board, detections, selection_camera, required_tags, required_corners)
            if selected is None:
                continue
            permutation, rmse = selected
            if args.max_pose_rmse > 0.0 and rmse > args.max_pose_rmse:
                continue
            object_points, image_points, tag_count = build_points_for_board(board, detections, permutation)
            observations.append(
                BoardObservation(
                    image_path=image_path,
                    board_key=board.key,
                    object_points=object_points,
                    image_points=image_points,
                    tag_count=tag_count,
                    corner_permutation=permutation,
                    pose_rmse_px=rmse,
                )
            )

    if image_size is None:
        raise RuntimeError(f"没有可用图片: {camera.name}")
    return image_size, observations, len(image_paths)


def calibrate_pinhole(
    args: argparse.Namespace,
    camera: CameraModel,
    image_size: tuple[int, int],
    observations: list[BoardObservation],
) -> tuple[float, np.ndarray, np.ndarray]:
    matrix = camera.matrix.copy()
    if args.allow_rational:
        distortion = camera.distortion.copy() if args.use_current_distortion else np.zeros((8, 1), dtype=np.float64)
    else:
        distortion = camera.distortion.reshape(-1)[:5].reshape(-1, 1).copy() if args.use_current_distortion else np.zeros((5, 1), dtype=np.float64)

    flags = cv2.CALIB_USE_INTRINSIC_GUESS
    if args.fix_aspect_ratio:
        flags |= cv2.CALIB_FIX_ASPECT_RATIO
    if args.fix_principal_point:
        flags |= cv2.CALIB_FIX_PRINCIPAL_POINT
    if args.fix_distortion:
        flags |= cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
    if args.allow_rational:
        flags |= cv2.CALIB_RATIONAL_MODEL
    else:
        flags |= cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6

    object_points = [obs.object_points.astype(np.float32) for obs in observations]
    image_points = [obs.image_points.astype(np.float32) for obs in observations]
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-9)
    rms, fitted_matrix, fitted_distortion, _, _ = cv2.calibrateCamera(
        object_points,
        image_points,
        image_size,
        matrix,
        distortion,
        flags=flags,
        criteria=criteria,
    )

    padded = np.zeros((8, 1), dtype=np.float64)
    flat = fitted_distortion.reshape(-1)
    padded[: min(len(flat), 8), 0] = flat[: min(len(flat), 8)]
    if args.fix_distortion:
        padded = camera.distortion.copy()
    return float(rms), fitted_matrix, padded


def calibrate_fisheye(
    args: argparse.Namespace,
    camera: CameraModel,
    image_size: tuple[int, int],
    observations: list[BoardObservation],
) -> tuple[float, np.ndarray, np.ndarray]:
    matrix = camera.matrix.copy()
    distortion = camera.distortion.reshape(4, 1).copy() if args.use_current_distortion else np.zeros((4, 1), dtype=np.float64)
    flags = cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    if args.fix_principal_point:
        flags |= cv2.fisheye.CALIB_FIX_PRINCIPAL_POINT
    if args.fix_distortion:
        flags |= (
            cv2.fisheye.CALIB_FIX_K1
            | cv2.fisheye.CALIB_FIX_K2
            | cv2.fisheye.CALIB_FIX_K3
            | cv2.fisheye.CALIB_FIX_K4
        )

    object_points = [obs.object_points.astype(np.float64).reshape(-1, 1, 3) for obs in observations]
    image_points = [obs.image_points.astype(np.float64).reshape(-1, 1, 2) for obs in observations]
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-9)
    rms, fitted_matrix, fitted_distortion, _, _ = cv2.fisheye.calibrate(
        object_points,
        image_points,
        image_size,
        matrix,
        distortion,
        flags=flags,
        criteria=criteria,
    )
    if args.fix_distortion:
        fitted_distortion = camera.distortion.copy()
    return float(rms), fitted_matrix, fitted_distortion.reshape(4, 1)


def calibrate_camera(
    args: argparse.Namespace,
    cfg: RunConfig,
    camera_path: Path,
) -> CameraResult:
    camera = load_camera_model(camera_path)
    board_entries = resolve_camera_board_keys(camera_path, cfg)
    boards = [load_board_model(key, path, cfg.unit_scale) for key, path in board_entries]
    image_size, observations, image_count = collect_observations(args, cfg, camera, boards)
    if len(observations) < args.min_views:
        raise RuntimeError(
            f"{camera.name} 有效板观测不足: {len(observations)} < {args.min_views}，可检查图片、board 配置或调低 --min-views"
        )

    if camera.model == "fisheye":
        rms, matrix, distortion = calibrate_fisheye(args, camera, image_size, observations)
    else:
        rms, matrix, distortion = calibrate_pinhole(args, camera, image_size, observations)
    return CameraResult(camera=camera, rms=rms, matrix=matrix, distortion=distortion, observations=observations, board_count=len(boards), image_count=image_count)


def format_float(value: float) -> str:
    if abs(value) < 5e-16:
        value = 0.0
    return f"{value:.15g}"


def next_backup_path(path: Path) -> Path:
    base = path.with_suffix(path.suffix + ".bak")
    if not base.exists():
        return base
    for index in range(1, 1000):
        candidate = path.with_suffix(path.suffix + f".bak.{index}")
        if not candidate.exists():
            return candidate
    raise RuntimeError(f"备份文件过多: {path}")


def replace_scalar_values(text: str, values: dict[str, float]) -> str:
    remaining = set(values)
    pattern = re.compile(r"^(\s*)([A-Za-z0-9_]+)(\s*:\s*)([^#\r\n]*?)(\s*(?:#.*)?)(\r?\n?)$")
    lines = text.splitlines(keepends=True)

    for index, line in enumerate(lines):
        match = pattern.match(line)
        if match is None:
            continue
        key = match.group(2)
        if key not in remaining:
            continue
        lines[index] = f"{match.group(1)}{key}{match.group(3)}{format_float(values[key])}{match.group(5)}{match.group(6)}"
        remaining.remove(key)

    if remaining:
        raise ValueError(f"配置中缺少待更新字段: {sorted(remaining)}")
    return "".join(lines)


def write_camera_config(result: CameraResult, make_backup: bool) -> Path | None:
    camera = result.camera
    values = {
        "fx": float(result.matrix[0, 0]),
        "fy": float(result.matrix[1, 1]),
        "cx": float(result.matrix[0, 2]),
        "cy": float(result.matrix[1, 2]),
    }
    if camera.model == "fisheye":
        flat = result.distortion.reshape(-1)
        values.update({"k1": float(flat[0]), "k2": float(flat[1]), "k3": float(flat[2]), "k4": float(flat[3])})
    else:
        flat = result.distortion.reshape(-1)
        values.update(
            {
                "k1": float(flat[0]),
                "k2": float(flat[1]),
                "p1": float(flat[2]),
                "p2": float(flat[3]),
                "k3": float(flat[4]),
                "k4": float(flat[5]),
                "k5": float(flat[6]),
                "k6": float(flat[7]),
            }
        )

    text = camera.path.read_text(encoding="utf-8")
    updated = replace_scalar_values(text, values)
    if updated == text:
        return None

    backup_path: Path | None = None
    if make_backup:
        backup_path = next_backup_path(camera.path)
        shutil.copy2(camera.path, backup_path)
    camera.path.write_text(updated, encoding="utf-8")
    return backup_path


def print_result(result: CameraResult, wrote: bool, backup_path: Path | None) -> None:
    old_k = result.camera.matrix
    new_k = result.matrix
    board_names = sorted({obs.board_key for obs in result.observations})
    print(f"[{result.camera.name}] config={result.camera.path}")
    print(
        f"  model={result.camera.model} images={result.image_count} boards={result.board_count} "
        f"used_boards={len(board_names)} views={len(result.observations)} rms={result.rms:.6f}px"
    )
    print(
        "  K: "
        f"fx {old_k[0, 0]:.9g} -> {new_k[0, 0]:.9g}, "
        f"fy {old_k[1, 1]:.9g} -> {new_k[1, 1]:.9g}, "
        f"cx {old_k[0, 2]:.9g} -> {new_k[0, 2]:.9g}, "
        f"cy {old_k[1, 2]:.9g} -> {new_k[1, 2]:.9g}"
    )
    print(f"  used_board_keys={', '.join(board_names)}")
    if wrote:
        if backup_path is not None:
            print(f"  写回完成，备份: {backup_path}")
        else:
            print("  写回完成，未生成备份")
    else:
        print("  dry-run，未写回；加 --write 可更新配置")


def main() -> int:
    args = parse_args()
    cfg = resolve_run_config(args.main_config)
    camera_paths = resolve_camera_config_paths(args, cfg)

    failed = False
    for camera_path in camera_paths:
        try:
            result = calibrate_camera(args, cfg, camera_path)
            backup_path = write_camera_config(result, make_backup=not args.no_backup) if args.write else None
            print_result(result, wrote=args.write, backup_path=backup_path)
        except Exception as exc:
            failed = True
            print(f"[{camera_path.stem}] 失败: {exc}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
