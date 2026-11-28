"""
Web based 3D visualization of the Bit-Bots stack (viser), replacing RViz2.

Open http://<host>:8080 in a browser. Displayable topics are discovered automatically and can be toggled
in the "Displays" folder:

- tf frames (``/tf``, ``/tf_static``) relative to a selectable fixed frame (``auto``: the first available of
  ``map``, ``odom`` and ``base_link``)
- robot model from the latched ``/robot_description`` (or a URDF file, ``--urdf``; needs ``yourdfpy``), driven by
  ``/joint_states``
- ``foxglove.SceneUpdate`` (arrows, cubes, spheres, cylinders, lines, texts)
- ``foxglove.PointCloud`` (with optional red/green/blue/alpha fields)
- ``foxglove.Grid`` (maps), ``foxglove.RawImage`` / ``foxglove.CompressedImage`` (camera images)
- ``geometry_msgs.PoseStamped`` / ``PoseWithCovarianceStamped`` (with covariance ellipse), ``nav_msgs.Path``
- ``soccer_vision_3d_msgs`` balls, robots and goal posts

Interactive tools publish ``/initialpose`` (localization) and ``/goal_pose`` (path planning):
click on the field for the position, click again for the direction.
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import socket
import threading
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import viser

from bitbots_core import LookupError, Node, Qos
from bitbots_core.msgs import foxglove, geometry_msgs, nav_msgs, sensor_msgs, soccer_vision_3d_msgs, std_msgs
from bitbots_core.paths import find_package

# Latched topic with the address of the viser server (bb-web embeds the visualization from there)
ADDRESS_TOPIC = "/viz/address"
# Fixed frames that "auto" chooses from, in this order
AUTO_FIXED_FRAMES = ("map", "odom", "base_link")

# Colors of the Bit-Bots website (bit-bots.de)
CYAN_DARK = (0, 167, 172)
CANVAS = (226, 245, 246)
PITCH = (205, 238, 240)
GRID_CELL = (170, 214, 218)
GRID_SECTION = (63, 63, 63)

_NUMPY_TYPES = {
    1: np.uint8,
    2: np.int8,
    3: np.uint16,
    4: np.int16,
    5: np.uint32,
    6: np.int32,
    7: np.float32,
    8: np.float64,
}


def quat_wxyz(q: Any) -> tuple[float, float, float, float]:
    return (q.w, q.x, q.y, q.z) if (q.w or q.x or q.y or q.z) else (1.0, 0.0, 0.0, 0.0)


def quat_mul(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate(q: tuple[float, ...], v: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    u = np.array([x, y, z])
    return 2.0 * np.dot(u, v) * u + (w * w - np.dot(u, u)) * v + 2.0 * w * np.cross(u, v)


def color_tuple(c: Any, default: tuple[int, int, int] = (200, 200, 200)) -> tuple[int, int, int]:
    if c is None:
        return default
    return (int(c.r * 255), int(c.g * 255), int(c.b * 255))


def yaw_quat(yaw: float) -> geometry_msgs.Quaternion:
    return geometry_msgs.Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def apply_theme(server: viser.ViserServer) -> None:
    """Applies the style of the Bit-Bots website (logo, brand color, light pitch colored background)."""
    logo = (Path(__file__).parent / "assets" / "bitbots-logo.png").read_bytes()
    logo_url = "data:image/png;base64," + base64.b64encode(logo).decode()
    server.gui.configure_theme(
        titlebar_content=viser.theme.TitlebarConfig(
            buttons=(),
            image=viser.theme.TitlebarImage(
                image_url_light=logo_url, image_url_dark=logo_url, image_alt="Bit-Bots", href=None
            ),
        ),
        control_layout="collapsible",
        dark_mode=False,
        show_logo=False,
        show_share_button=False,  # needs internet access
        brand_color=CYAN_DARK,
    )
    # Vertical gradient from the website's canvas color to its pitch color
    t = np.linspace(0.0, 1.0, 64)[:, None, None]
    gradient = (np.array(CANVAS) * (1 - t) + np.array(PITCH) * t).astype(np.uint8)
    server.scene.set_background_image(np.repeat(gradient, 2, axis=1), format="png")


class Viz:
    def __init__(self, node: Node, port: int, fixed_frame: str, urdf: str | None) -> None:
        self.node = node
        self.server = viser.ViserServer(port=port, label="Bit-Bots")
        apply_theme(self.server)
        # viser takes the next free port if the requested one is in use, so announce the actual one
        self.address_publisher = node.publisher(ADDRESS_TOPIC, std_msgs.String, Qos.latched_qos())
        address = {"host": socket.gethostname(), "port": self.server.get_port()}
        self.address_publisher.publish(std_msgs.String(data=json.dumps(address)))
        if self.server.get_port() != port:
            node.log.warning(f"Port {port} is in use, the visualization runs on port {self.server.get_port()}")
        self.server.scene.add_grid(
            "/ground",
            width=12,
            height=9,
            cell_size=0.5,
            plane="xy",
            cell_color=GRID_CELL,
            section_color=GRID_SECTION,
            section_size=1.0,
        )
        self.frames: set[str] = set()
        self.frame_handles: dict[str, Any] = {}
        self.label_handles: dict[str, Any] = {}
        self.handles: dict[str, list[Any]] = {}
        self.subscriptions: dict[str, int] = {}
        self.lock = threading.Lock()
        self.urdf_vis: Any = None

        gui = self.server.gui
        with gui.add_folder("View"):
            self.fixed_frame = gui.add_text("Fixed frame", fixed_frame)
            self.show_frames = gui.add_checkbox("Show tf frames", True)
            self.show_labels = gui.add_checkbox("Show frame names", False)
        with gui.add_folder("Tools"):
            self.tool = gui.add_dropdown("Click tool", ("none", "initial pose", "goal"), initial_value="none")
            self.tool_status = gui.add_markdown("")
        self.displays_folder = gui.add_folder("Displays")
        self.toggles: dict[str, Any] = {}
        self.image_handles: dict[str, Any] = {}
        self.failed: set[str] = set()

        self.initialpose_pub = node.publisher("/initialpose", geometry_msgs.PoseWithCovarianceStamped)
        self.goal_pub = node.publisher("/goal_pose", geometry_msgs.PoseStamped)
        self.click_start: np.ndarray | None = None
        self.server.scene.on_pointer_event("click")(self.on_click)

        node.subscribe("/tf", foxglove.FrameTransforms, self.on_tf, Qos(depth=100))
        node.subscribe("/tf_static", foxglove.FrameTransforms, self.on_tf, Qos(depth=100, latched=True))
        if urdf:
            self.load_urdf(urdf)
        else:
            # The robot state publisher publishes the URDF latched
            node.subscribe("/robot_description", std_msgs.String, self.on_robot_description, Qos.latched_qos())
        node.timer(0.05, self.update_frames)
        node.timer(2.0, self.discover)
        self.discover()

    # ------------------------------------------------------------------ tf

    def on_tf(self, msg: foxglove.FrameTransforms) -> None:
        for t in msg.transforms:
            self.frames.add(t.parent_frame_id)
            self.frames.add(t.child_frame_id)

    def current_fixed_frame(self) -> str:
        """The fixed frame of the view (``auto``: the first available of :data:`AUTO_FIXED_FRAMES`)"""
        fixed = self.fixed_frame.value.strip()
        if fixed not in ("", "auto"):
            return fixed
        return next((f for f in AUTO_FIXED_FRAMES if f in self.frames), AUTO_FIXED_FRAMES[-1])

    def frame_pose(self, frame: str) -> tuple[tuple[float, float, float, float], np.ndarray] | None:
        """Pose of ``frame`` in the fixed frame (latest)."""
        fixed = self.current_fixed_frame()
        if frame in ("", fixed):
            return (1.0, 0.0, 0.0, 0.0), np.zeros(3)
        try:
            t = self.node.tf.lookup_transform(fixed, frame).transform
        except LookupError:
            return None
        return quat_wxyz(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])

    def update_frames(self) -> None:
        for frame in sorted(self.frames):
            pose = self.frame_pose(frame) if self.show_frames.value else None
            handle = self.frame_handles.get(frame)
            if pose is None:
                if handle is not None:
                    handle.visible = False
                continue
            if handle is None:
                handle = self.server.scene.add_frame(f"/tf/{frame}", axes_length=0.1, axes_radius=0.005)
                self.frame_handles[frame] = handle
                self.label_handles[frame] = self.server.scene.add_label(
                    f"/tf/{frame}/label", frame, font_size_mode="screen", font_screen_scale=0.6
                )
            handle.wxyz, handle.position, handle.visible = pose[0], pose[1], True
            self.label_handles[frame].visible = self.show_labels.value
        if self.urdf_vis is not None:
            if self.joints_changed:
                # Forward kinematics and the scene update are expensive, so they run at the render rate and not for
                # every joint state message
                self.joints_changed = False
                self.urdf_vis.update_cfg(self.joint_cfg)
            pose = self.frame_pose(self.urdf_root)
            if pose is not None:
                self.robot_root.wxyz, self.robot_root.position = pose

    # ------------------------------------------------------------------ robot model

    def on_robot_description(self, msg: std_msgs.String) -> None:
        if self.urdf_vis is None and msg.data:
            self.load_urdf(urdf_text=msg.data)

    def load_urdf(self, path: str | None = None, urdf_text: str | None = None) -> None:
        """Loads the robot model from a file or from the URDF text (``package://`` paths of the meshes are resolved
        with the packages of the workspace)."""
        try:
            import yourdfpy
            from viser.extras import ViserUrdf
        except ImportError:
            self.node.log.warning("yourdfpy is not installed, the robot model is not shown")
            return

        if urdf_text is not None:

            def resolve(fname: str) -> str:
                if fname.startswith("package://"):
                    package, _, rest = fname.removeprefix("package://").partition("/")
                    return str(find_package(package) / rest)
                return fname

            try:
                source: Any = yourdfpy.URDF.load(io.StringIO(urdf_text), filename_handler=resolve)
            except Exception as e:  # noqa: BLE001
                self.node.log.error(f"Cannot load the robot description: {e}")
                return
        else:
            source = Path(path or "")
        self.urdf_root = "base_link"
        self.robot_root = self.server.scene.add_frame("/robot", show_axes=False)
        urdf_vis = ViserUrdf(self.server, source, root_node_name="/robot")
        self.joint_names = list(urdf_vis.get_actuated_joint_names())
        self.joint_cfg = np.zeros(len(self.joint_names))
        self.joints_changed = True
        # Set last: the frame update uses the model as soon as it is set
        self.urdf_vis = urdf_vis
        self.node.subscribe("/joint_states", sensor_msgs.JointState, self.on_joint_states, Qos.sensor())

    def on_joint_states(self, msg: sensor_msgs.JointState) -> None:
        for name, pos in zip(msg.name, msg.position, strict=False):
            if name in self.joint_names:
                self.joint_cfg[self.joint_names.index(name)] = pos
        self.joints_changed = True

    # ------------------------------------------------------------------ topic discovery

    def handlers(self) -> dict[str, tuple[Any, Callable[[str, Any], None]]]:
        return {
            "foxglove.SceneUpdate": (foxglove.SceneUpdate, self.show_scene_update),
            "foxglove.PointCloud": (foxglove.PointCloud, self.show_point_cloud),
            "foxglove.Grid": (foxglove.Grid, self.show_grid),
            "foxglove.RawImage": (foxglove.RawImage, self.show_raw_image),
            "foxglove.CompressedImage": (foxglove.CompressedImage, self.show_compressed_image),
            "foxglove.PosesInFrame": (foxglove.PosesInFrame, self.show_poses_in_frame),
            "geometry_msgs.PoseStamped": (geometry_msgs.PoseStamped, self.show_pose_stamped),
            "geometry_msgs.PoseWithCovarianceStamped": (geometry_msgs.PoseWithCovarianceStamped, self.show_pose_cov),
            "nav_msgs.Path": (nav_msgs.Path, self.show_path),
            "soccer_vision_3d_msgs.BallArray": (soccer_vision_3d_msgs.BallArray, self.show_balls),
            "soccer_vision_3d_msgs.RobotArray": (soccer_vision_3d_msgs.RobotArray, self.show_robots),
            "soccer_vision_3d_msgs.GoalpostArray": (soccer_vision_3d_msgs.GoalpostArray, self.show_goalposts),
        }

    def discover(self) -> None:
        handlers = self.handlers()
        for topic, type_name in sorted(self.node.topics().items()):
            if type_name not in handlers or topic in self.toggles:
                continue
            with self.displays_folder:
                toggle = self.server.gui.add_checkbox(f"{topic}", not type_name.endswith("Image"))
            self.toggles[topic] = toggle
            toggle.on_update(lambda _, t=topic, n=type_name: self.set_subscribed(t, n))
            self.set_subscribed(topic, type_name)

    def set_subscribed(self, topic: str, type_name: str) -> None:
        msg_type, handler = self.handlers()[type_name]
        if self.toggles[topic].value and topic not in self.subscriptions:
            latched = type_name == "foxglove.Grid"
            self.subscriptions[topic] = self.node.subscribe(
                topic, msg_type, lambda m, t=topic, h=handler: self.safe(h, t, m), Qos(depth=1, latched=latched)
            )
        elif not self.toggles[topic].value and topic in self.subscriptions:
            self.node.destroy(self.subscriptions.pop(topic))
            self.clear(topic)

    def safe(self, handler: Callable[[str, Any], None], topic: str, msg: Any) -> None:
        """Errors of a display are logged (once per topic) instead of stopping the visualization."""
        try:
            handler(topic, msg)
        except Exception as e:  # noqa: BLE001
            if topic not in self.failed:
                self.failed.add(topic)
                self.node.log.error(f"Cannot display {topic}: {e!r}")

    def clear(self, key: str) -> None:
        for h in self.handles.pop(key, []):
            h.remove()

    def replace(self, key: str, new: list[Any]) -> None:
        self.clear(key)
        self.handles[key] = new

    # ------------------------------------------------------------------ displays

    def in_frame(
        self, frame: str, wxyz: tuple[float, ...], position: np.ndarray
    ) -> tuple[tuple[float, ...], np.ndarray] | None:
        """Transforms a pose given in ``frame`` into the fixed frame."""
        fp = self.frame_pose(frame)
        if fp is None:
            return None
        fq, fpos = fp
        return quat_mul(fq, wxyz), fpos + quat_rotate(fq, np.asarray(position, dtype=float))

    def show_scene_update(self, topic: str, msg: foxglove.SceneUpdate) -> None:
        for d in msg.deletions:
            self.clear(f"{topic}/{d.id}")
        scene = self.server.scene
        for e in msg.entities:
            base = f"/topics{topic}/{e.id or 'entity'}"
            frame = self.in_frame(e.frame_id, (1.0, 0.0, 0.0, 0.0), np.zeros(3))
            if frame is None:
                continue
            fq, fpos = frame
            root = scene.add_frame(base, show_axes=False, wxyz=fq, position=fpos)
            handles: list[Any] = []
            if e.arrows:
                segments, colors = [], []
                for a in e.arrows:
                    q = quat_wxyz(a.pose.orientation)
                    p = np.array([a.pose.position.x, a.pose.position.y, a.pose.position.z])
                    length = a.shaft_length + a.head_length
                    tip = p + quat_rotate(q, np.array([length, 0.0, 0.0]))
                    segments.append([p, tip])
                    for side in (1, -1):
                        segments.append(
                            [tip, p + quat_rotate(q, np.array([length - a.head_length, side * a.head_diameter, 0.0]))]
                        )
                    colors += [color_tuple(a.color)] * 3
                pts = np.array(segments, dtype=np.float32)
                cols = np.repeat(np.array(colors, dtype=np.uint8)[:, None, :], 2, axis=1)
                handles.append(scene.add_line_segments(f"{base}/arrows", pts, cols, thickness=0.01))
            for i, c in enumerate(e.cubes):
                handles.append(
                    scene.add_box(
                        f"{base}/cube{i}",
                        color_tuple(c.color),
                        (c.size.x, c.size.y, c.size.z),
                        wxyz=quat_wxyz(c.pose.orientation),
                        position=(c.pose.position.x, c.pose.position.y, c.pose.position.z),
                        opacity=c.color.a if c.color else None,
                    )
                )
            for i, s in enumerate(e.spheres):
                handles.append(
                    scene.add_icosphere(
                        f"{base}/sphere{i}",
                        radius=max(s.size.x, 1e-3) / 2,
                        color=color_tuple(s.color),
                        position=(s.pose.position.x, s.pose.position.y, s.pose.position.z),
                        subdivisions=2,
                    )
                )
            for i, c in enumerate(e.cylinders):
                handles.append(
                    scene.add_box(
                        f"{base}/cylinder{i}",
                        color_tuple(c.color),
                        (c.size.x, c.size.y, c.size.z),
                        wxyz=quat_wxyz(c.pose.orientation),
                        position=(c.pose.position.x, c.pose.position.y, c.pose.position.z),
                    )
                )
            for i, line in enumerate(e.lines):
                pts = np.array([[p.x, p.y, p.z] for p in line.points], dtype=np.float32)
                if len(pts) < 2:
                    continue
                if line.type == foxglove.LinePrimitive.Type.LINE_LIST:
                    segs = pts[: len(pts) // 2 * 2].reshape(-1, 2, 3)
                else:
                    closed = np.vstack([pts, pts[:1]]) if line.type == foxglove.LinePrimitive.Type.LINE_LOOP else pts
                    segs = np.stack([closed[:-1], closed[1:]], axis=1)
                handles.append(
                    scene.add_line_segments(
                        f"{base}/line{i}", segs, color_tuple(line.color), thickness=max(line.thickness, 0.005)
                    )
                )
            for i, t in enumerate(e.texts):
                handles.append(
                    scene.add_label(
                        f"{base}/text{i}", t.text, position=(t.pose.position.x, t.pose.position.y, t.pose.position.z)
                    )
                )
            del handles  # children are removed together with the root
            self.replace(f"{topic}/{e.id}", [root])

    def cloud_points(self, msg: foxglove.PointCloud) -> tuple[np.ndarray, np.ndarray]:
        fields = {f.name: f for f in msg.fields}
        n = len(msg.data) // max(msg.point_stride, 1)
        raw = np.frombuffer(msg.data, dtype=np.uint8)[: n * msg.point_stride].reshape(n, msg.point_stride)

        def column(name: str, default: float = 0.0) -> np.ndarray:
            f = fields.get(name)
            if f is None:
                return np.full(n, default, dtype=np.float32)
            dt = np.dtype(_NUMPY_TYPES.get(f.type, np.float32))
            return raw[:, f.offset : f.offset + dt.itemsize].copy().view(dt).reshape(n).astype(np.float32)

        points = np.stack([column("x"), column("y"), column("z")], axis=1)
        if n == 0:
            return points, np.zeros((0, 3), dtype=np.uint8)
        if "red" in fields:
            rgb = np.stack([column("red"), column("green"), column("blue")], axis=1)
            colors = (np.clip(rgb if rgb.max() > 1.0 else rgb * 255, 0, 255)).astype(np.uint8)
        else:
            colors = np.tile(np.array([[255, 255, 255]], dtype=np.uint8), (n, 1))
        return points, colors

    def show_point_cloud(self, topic: str, msg: foxglove.PointCloud) -> None:
        pose = self.in_frame(
            msg.frame_id,
            quat_wxyz(msg.pose.orientation),
            np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
        )
        if pose is None:
            return
        points, colors = self.cloud_points(msg)
        self.replace(
            topic,
            [
                self.server.scene.add_point_cloud(
                    f"/topics{topic}", points, colors, point_size=0.02, wxyz=pose[0], position=pose[1]
                )
            ],
        )

    def show_grid(self, topic: str, msg: foxglove.Grid) -> None:
        pose = self.in_frame(
            msg.frame_id,
            quat_wxyz(msg.pose.orientation),
            np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]),
        )
        if pose is None or not msg.fields or msg.column_count == 0:
            return
        f = msg.fields[0]
        dt = np.dtype(_NUMPY_TYPES.get(f.type, np.uint8))
        rows = len(msg.data) // msg.row_stride
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(rows, msg.row_stride)
        cells = raw[:, : msg.column_count * msg.cell_stride].reshape(rows, msg.column_count, msg.cell_stride)[
            :, :, f.offset : f.offset + dt.itemsize
        ]
        values = cells.copy().view(dt).reshape(rows, msg.column_count).astype(np.float32)
        lo, hi = float(values.min()), float(values.max())
        image = ((values - lo) / max(hi - lo, 1e-9) * 255).astype(np.uint8)
        image = np.flipud(image)  # image rows go downwards, grid rows upwards
        w, h = msg.column_count * msg.cell_size.x, rows * msg.cell_size.y
        center = pose[1] + quat_rotate(pose[0], np.array([w / 2, h / 2, -0.001]))
        rgb = np.repeat(image[:, :, None], 3, axis=2)
        self.replace(
            topic,
            [
                self.server.scene.add_image(
                    f"/topics{topic}", rgb, w, h, wxyz=pose[0], position=center, cast_shadow=False
                )
            ],
        )

    def gui_image(self, topic: str, image: np.ndarray) -> None:
        handle = self.image_handles.get(topic)
        if handle is None:
            with self.displays_folder:
                self.image_handles[topic] = self.server.gui.add_image(image, label=topic, format="jpeg")
        else:
            handle.image = image

    def show_raw_image(self, topic: str, msg: foxglove.RawImage) -> None:
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.encoding in ("rgb8", "bgr8"):
            img = (
                data[: msg.height * msg.step]
                .reshape(msg.height, msg.step)[:, : msg.width * 3]
                .reshape(msg.height, msg.width, 3)
            )
            if msg.encoding == "bgr8":
                img = img[:, :, ::-1]
        elif msg.encoding in ("mono8", "8UC1"):
            img = np.repeat(
                data[: msg.height * msg.step].reshape(msg.height, msg.step)[:, : msg.width, None], 3, axis=2
            )
        else:
            return
        self.gui_image(topic, np.ascontiguousarray(img))

    def show_compressed_image(self, topic: str, msg: foxglove.CompressedImage) -> None:
        try:
            from PIL import Image
        except ImportError:
            return
        self.gui_image(topic, np.asarray(Image.open(io.BytesIO(msg.data)).convert("RGB")))

    def axes(self, key: str, frame: str, pose: Any, length: float = 0.25) -> list[Any]:
        p = self.in_frame(
            frame, quat_wxyz(pose.orientation), np.array([pose.position.x, pose.position.y, pose.position.z])
        )
        if p is None:
            return []
        return [self.server.scene.add_frame(key, axes_length=length, axes_radius=0.01, wxyz=p[0], position=p[1])]

    def show_pose_stamped(self, topic: str, msg: geometry_msgs.PoseStamped) -> None:
        self.replace(topic, self.axes(f"/topics{topic}", msg.header.frame_id, msg.pose))

    def show_pose_cov(self, topic: str, msg: geometry_msgs.PoseWithCovarianceStamped) -> None:
        handles = self.axes(f"/topics{topic}", msg.header.frame_id, msg.pose.pose, 0.3)
        cov = np.array(list(msg.pose.covariance)).reshape(6, 6)[:2, :2] if len(msg.pose.covariance) == 36 else None
        if handles and cov is not None and np.all(np.isfinite(cov)):
            vals, vecs = np.linalg.eigh(cov)
            t = np.linspace(0, 2 * np.pi, 40)
            ring = (vecs @ (np.sqrt(np.maximum(vals, 0))[:, None] * np.stack([np.cos(t), np.sin(t)]))).T
            p = msg.pose.pose.position
            pts = np.column_stack([ring + [p.x, p.y], np.full(len(t), p.z + 0.01)])
            segs = np.stack([pts[:-1], pts[1:]], axis=1).astype(np.float32)
            frame = self.in_frame(msg.header.frame_id, (1.0, 0.0, 0.0, 0.0), np.zeros(3))
            if frame is not None:
                handles.append(
                    self.server.scene.add_line_segments(
                        f"/topics{topic}_cov", segs, (255, 120, 0), thickness=0.01, wxyz=frame[0], position=frame[1]
                    )
                )
        self.replace(topic, handles)

    def show_path(self, topic: str, msg: nav_msgs.Path) -> None:
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses], dtype=np.float32)
        frame = self.in_frame(msg.header.frame_id, (1.0, 0.0, 0.0, 0.0), np.zeros(3))
        if len(pts) < 2 or frame is None:
            self.clear(topic)
            return
        segs = np.stack([pts[:-1], pts[1:]], axis=1)
        self.replace(
            topic,
            [
                self.server.scene.add_line_segments(
                    f"/topics{topic}", segs, (40, 200, 80), thickness=0.02, wxyz=frame[0], position=frame[1]
                )
            ],
        )

    def show_poses_in_frame(self, topic: str, msg: foxglove.PosesInFrame) -> None:
        handles = []
        for i, pose in enumerate(msg.poses):
            handles += self.axes(f"/topics{topic}/{i}", msg.frame_id, pose, 0.15)
        self.replace(topic, handles)

    def objects(self, topic: str, frame_id: str, items: list[tuple[str, Any, Callable[..., Any]]]) -> None:
        frame = self.in_frame(frame_id, (1.0, 0.0, 0.0, 0.0), np.zeros(3))
        if frame is None:
            return
        root = self.server.scene.add_frame(f"/topics{topic}", show_axes=False, wxyz=frame[0], position=frame[1])
        for name, position, make in items:
            make(f"/topics{topic}/{name}", position)
        self.replace(topic, [root])

    def show_balls(self, topic: str, msg: soccer_vision_3d_msgs.BallArray) -> None:
        self.objects(
            topic,
            msg.header.frame_id,
            [
                (
                    f"ball{i}",
                    (b.center.x, b.center.y, b.center.z),
                    lambda n, p: self.server.scene.add_icosphere(
                        n, radius=0.075, color=(255, 140, 0), position=p, subdivisions=2
                    ),
                )
                for i, b in enumerate(msg.balls)
            ],
        )

    def show_robots(self, topic: str, msg: soccer_vision_3d_msgs.RobotArray) -> None:
        def make(r: Any) -> Callable[..., Any]:
            team = r.attributes.team
            color = (60, 90, 230) if team == 1 else (230, 60, 60) if team == 2 else (160, 160, 160)
            size = (max(r.bb.size.x, 0.2), max(r.bb.size.y, 0.2), max(r.bb.size.z, 0.6))
            return lambda n, p: self.server.scene.add_box(
                n, color, size, position=p, wxyz=quat_wxyz(r.bb.center.orientation), opacity=0.6
            )

        self.objects(
            topic,
            msg.header.frame_id,
            [
                (f"robot{i}", (r.bb.center.position.x, r.bb.center.position.y, r.bb.center.position.z), make(r))
                for i, r in enumerate(msg.robots)
            ],
        )

    def show_goalposts(self, topic: str, msg: soccer_vision_3d_msgs.GoalpostArray) -> None:
        self.objects(
            topic,
            msg.header.frame_id,
            [
                (
                    f"post{i}",
                    (g.bb.center.position.x, g.bb.center.position.y, 0.4),
                    lambda n, p: self.server.scene.add_box(n, (240, 240, 240), (0.1, 0.1, 0.8), position=p),
                )
                for i, g in enumerate(msg.posts)
            ],
        )

    # ------------------------------------------------------------------ tools

    def on_click(self, event: viser.ScenePointerEvent) -> None:
        if self.tool.value == "none" or event.ray_origin is None or event.ray_direction is None:
            return
        origin, direction = np.array(event.ray_origin), np.array(event.ray_direction)
        if abs(direction[2]) < 1e-6:
            return
        point = origin - origin[2] / direction[2] * direction  # intersection with the ground plane
        if self.click_start is None:
            self.click_start = point
            self.tool_status.content = f"Position ({point[0]:.2f}, {point[1]:.2f}) set, click again for the direction"
            return
        start, self.click_start = self.click_start, None
        yaw = math.atan2(point[1] - start[1], point[0] - start[0])
        stamp = self.node.now().to_msg()
        frame = self.current_fixed_frame()
        if self.tool.value == "initial pose":
            msg = geometry_msgs.PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = frame, stamp
            msg.pose.pose.position = geometry_msgs.Point(x=float(start[0]), y=float(start[1]))
            msg.pose.pose.orientation = yaw_quat(yaw)
            self.initialpose_pub.publish(msg)
        else:
            goal = geometry_msgs.PoseStamped()
            goal.header.frame_id, goal.header.stamp = frame, stamp
            goal.pose.position = geometry_msgs.Point(x=float(start[0]), y=float(start[1]))
            goal.pose.orientation = yaw_quat(yaw)
            self.goal_pub.publish(goal)
        self.tool_status.content = (
            f"Published {self.tool.value} ({start[0]:.2f}, {start[1]:.2f}, {math.degrees(yaw):.0f}°)"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument(
        "--fixed-frame", default="auto", help="Fixed frame (auto: the first available of map, odom and base_link)"
    )
    parser.add_argument("--urdf", help="URDF file of the robot model (default: the latched /robot_description)")
    args, rest = parser.parse_known_args()
    node = Node("bitbots_viz", rest)
    Viz(node, args.port, args.fixed_frame, args.urdf)
    node.spin()


if __name__ == "__main__":
    main()
