"""Pygame renderer: side-by-side TRUE WORLD and ROBOT'S MAP with glass HUD.

This is the only module that converts metres to pixels.  It reads snapshot
dictionaries produced by core.flow.SimSession and never changes simulation state.
"""

from __future__ import annotations

import math
from typing import Any

import pygame

from core.types import Point, Pose, Rect
from ui import theme as config


class Panel:
    """Maps world coordinates in metres onto one square screen panel."""

    def __init__(self, x0: int, y0: int, size: int, map_w: float,
                 map_h: float, pad: int) -> None:
        """Create a panel geometry with a y-up world fitted inside it.

        Inputs:
            x0, y0: top-left corner of the panel on screen (px)
            size: panel width and height (px)
            map_w, map_h: world size in metres
            pad: space inside the panel reserved for axes/ticks (px)
        Returns:
            None; stores the panel rectangle, scale and map origin
        """
        self.x0 = x0
        self.y0 = y0
        self.size = size
        self.rect = pygame.Rect(x0, y0, size, size)
        avail = size - 2 * pad
        self.scale = min(avail / map_w, avail / map_h)
        map_px_w = map_w * self.scale
        map_px_h = map_h * self.scale
        self.map_left = x0 + pad + (avail - map_px_w) / 2.0
        self.map_top = y0 + pad + (avail - map_px_h) / 2.0
        self.map_bottom = self.map_top + map_px_h
        self.map_right = self.map_left + map_px_w
        self.map_w = map_w
        self.map_h = map_h

    def world_to_screen(self, wx: float, wy: float) -> tuple[int, int]:
        """Convert a world point (metres, y up) to screen pixels (y down).

        Inputs:
            wx, wy: world coordinates in metres
        Returns:
            (sx, sy) integer screen pixel coordinates
        """
        sx = self.map_left + wx * self.scale
        sy = self.map_bottom - wy * self.scale
        return int(round(sx)), int(round(sy))

    def screen_to_world(self, sx: float, sy: float) -> Point:
        """Convert screen pixels back to world coordinates in metres.

        Inputs:
            sx, sy: screen pixel coordinates
        Returns:
            (wx, wy) world coordinates in metres (y up)
        """
        wx = (sx - self.map_left) / self.scale
        wy = (self.map_bottom - sy) / self.scale
        return wx, wy

    def metres_to_px(self, metres: float) -> float:
        """Convert a length in metres to pixels using the panel scale.

        Inputs:
            metres: length in m
        Returns:
            length in pixels (float)
        """
        return metres * self.scale

    def rect_to_screen(self, rect: Rect) -> pygame.Rect:
        """Convert a world rectangle to a pygame.Rect.

        Inputs:
            rect: (x_min, y_min, x_max, y_max) in metres
        Returns:
            pygame.Rect covering that rectangle on screen
        """
        xmin, ymin, xmax, ymax = rect
        left = self.map_left + xmin * self.scale
        right = self.map_left + xmax * self.scale
        top = self.map_bottom - ymax * self.scale
        bottom = self.map_bottom - ymin * self.scale
        return pygame.Rect(int(round(left)), int(round(top)),
                           max(1, int(round(right - left))),
                           max(1, int(round(bottom - top))))


def create_fonts() -> dict[str, pygame.font.Font]:
    """Create the larger, clearer fonts used by the view.

    Inputs:
        none
    Returns:
        dict mapping logical font names to pygame.font.Font objects
    """
    def font(size: int, bold: bool = False) -> pygame.font.Font:
        """Create one system font at the requested size.

        Inputs:
            size: font size in points
            bold: if True, use the bold variant
        Returns:
            pygame.font.Font object
        """
        return pygame.font.SysFont(None, size, bold=bold)

    return {
        "title": font(28, True),
        "body": font(19),
        "small": font(15),
        "hud": font(19),
        "hud_small": font(16),
        "hud_bold": font(21),
        "label": font(19, True),
        "stat_label": font(14, True),
        "stat_value": font(22, True),
        "hud_chain": font(18),
        "hud_info": font(18),
    }


def fmt_number(value: float) -> str:
    """Format a float to two decimals, avoiding negative zero.

    Inputs:
        value: numeric value
    Returns:
        formatted string such as "0.40" or "0.00"
    """
    if abs(value) < 0.005:
        value = 0.0
    return f"{value:.2f}"


def draw_text(screen: pygame.Surface, text: Any, font: pygame.font.Font,
              color: tuple[int, int, int], pos: tuple[int, int],
              anchor: str = "topleft") -> None:
    """Draw a text string on the screen.

    Inputs:
        screen: target pygame Surface
        text: string to draw
        font: pygame.font.Font to use
        color: RGB tuple
        pos: (x, y) pixel position
        anchor: pygame.Rect attribute used for alignment ("topleft", etc.)
    Returns:
        None; draws onto the screen surface
    """
    image = font.render(str(text), True, color)
    rect = image.get_rect(**{anchor: pos})
    screen.blit(image, rect)


def draw_panel_frame(screen: pygame.Surface, panel: Panel, title: str,
                     fonts: dict[str, pygame.font.Font]) -> None:
    """Draw a panel background, border and short title.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        title: short title string shown above the panel
        fonts: dict of fonts from create_fonts()
    Returns:
        None; draws onto the screen surface
    """
    pygame.draw.rect(screen, config.COL_PANEL_BG, panel.rect, border_radius=0)
    pygame.draw.rect(screen, config.COL_GRID, panel.rect, width=2,
                     border_radius=0)
    draw_text(screen, title, fonts["title"], config.COL_TEXT,
              (panel.x0 + panel.size // 2, panel.y0 - 10), "midbottom")


def draw_axes_and_grid(screen: pygame.Surface, panel: Panel,
                       fonts: dict[str, pygame.font.Font],
                       tick_step: float | None = None,
                       show_grid: bool = True) -> None:
    """Draw x/y axes, tick labels in metres and optional grid lines.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        fonts: dict of fonts from create_fonts()
        tick_step: distance between ticks in m (None = choose automatically)
        show_grid: if True, draw light grid lines at each tick
    Returns:
        None; draws onto the screen surface
    """
    map_w, map_h = panel.map_w, panel.map_h
    if tick_step is None:
        tick_step = 1.0
        while max(map_w, map_h) / tick_step > 25:
            tick_step *= 2.0

    map_rect = pygame.Rect(int(panel.map_left), int(panel.map_top),
                           int(panel.map_right - panel.map_left),
                           int(panel.map_bottom - panel.map_top))
    pygame.draw.rect(screen, config.COL_UNKNOWN, map_rect)

    value = 0.0
    while value <= map_w + 1e-9:
        sx, _ = panel.world_to_screen(value, 0.0)
        if show_grid and 0 < sx < screen.get_width():
            pygame.draw.line(screen, config.COL_GRID,
                             (sx, int(panel.map_top)),
                             (sx, int(panel.map_bottom)), 1)
        pygame.draw.line(screen, config.COL_AXIS,
                         (sx, int(panel.map_bottom)),
                         (sx, int(panel.map_bottom) + 5), 1)
        draw_text(screen, f"{value:g}", fonts["small"], config.COL_MUTED,
                  (sx, int(panel.map_bottom) + 7), "midtop")
        value += tick_step

    value = 0.0
    while value <= map_h + 1e-9:
        _, sy = panel.world_to_screen(0.0, value)
        if show_grid:
            pygame.draw.line(screen, config.COL_GRID,
                             (int(panel.map_left), sy),
                             (int(panel.map_right), sy), 1)
        pygame.draw.line(screen, config.COL_AXIS,
                         (int(panel.map_left) - 5, sy),
                         (int(panel.map_left), sy), 1)
        draw_text(screen, f"{value:g}", fonts["small"], config.COL_MUTED,
                  (int(panel.map_left) - 8, sy), "midright")
        value += tick_step

    pygame.draw.line(screen, config.COL_AXIS,
                     (int(panel.map_left), int(panel.map_bottom)),
                     (int(panel.map_right), int(panel.map_bottom)), 2)
    pygame.draw.line(screen, config.COL_AXIS,
                     (int(panel.map_left), int(panel.map_top)),
                     (int(panel.map_left), int(panel.map_bottom)), 2)
    draw_text(screen, "x (m)", fonts["small"], config.COL_AXIS,
              (int((panel.map_left + panel.map_right) / 2),
               int(panel.map_bottom) + 24), "midtop")
    y_label = fonts["small"].render("y (m)", True, config.COL_AXIS)
    y_label = pygame.transform.rotate(y_label, 90)
    screen.blit(y_label, y_label.get_rect(
        center=(int(panel.x0) + 10,
                int((panel.map_top + panel.map_bottom) / 2))))


def draw_world_rects(screen: pygame.Surface, panel: Panel,
                     rects: list[Rect], color: tuple[int, int, int]) -> None:
    """Draw a list of world rectangles onto a panel.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        rects: list of (x_min, y_min, x_max, y_max) in metres
        color: RGB fill colour
    Returns:
        None; draws onto the screen surface
    """
    for rect in rects:
        pygame.draw.rect(screen, color, panel.rect_to_screen(rect))


def draw_markers(screen: pygame.Surface, panel: Panel,
                 snap: dict[str, Any],
                 fonts: dict[str, pygame.font.Font]) -> None:
    """Draw the start marker and goal marker on a panel.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
    Returns:
        None; draws onto the screen surface
    """
    p = snap["params"]
    sx, sy = panel.world_to_screen(p["start_x"], p["start_y"])
    pygame.draw.circle(screen, config.COL_START, (sx, sy), 6, 2)
    draw_text(screen, "S", fonts["label"], config.COL_START,
              (sx + 9, sy + 6), "topleft")
    gx, gy = panel.world_to_screen(*snap["goal"])
    pygame.draw.circle(screen, config.COL_GOAL, (gx, gy), 8, 2)
    pygame.draw.circle(screen, config.COL_GOAL, (gx, gy), 2)
    goal_text = f"G ({snap['goal'][0]:g},{snap['goal'][1]:g})"
    if gx > panel.map_right - 95:
        goal_pos, goal_anchor = (gx - 11, gy - 4), "bottomright"
    else:
        goal_pos, goal_anchor = (gx + 10, gy - 4), "bottomleft"
    if gy < panel.map_top + 24:
        goal_pos = (goal_pos[0], gy + 10)
        goal_anchor = ("topright" if goal_anchor == "bottomright"
                       else "topleft")
    draw_text(screen, goal_text, fonts["small"], config.COL_GOAL,
              goal_pos, goal_anchor)


def _robot_point(cx: float, cy: float, ux: float, uy: float,
                 px: float, py: float, lx: float, ly: float) -> tuple[int, int]:
    """Convert local robot-frame pixel offsets into a screen point.

    Inputs:
        cx, cy: robot centre on screen (px)
        ux, uy: unit forward direction on screen
        px, py: unit sideways (perpendicular) direction on screen
        lx, ly: local offsets along forward and sideways (px)
    Returns:
        (sx, sy) integer screen pixel coordinates
    """
    return (int(round(cx + lx * ux + ly * px)),
            int(round(cy + lx * uy + ly * py)))


def draw_robot_pose(screen: pygame.Surface, panel: Panel, pose: Pose,
                    color: tuple[int, int, int], label: str,
                    radius_m: float, label_side: str = "above",
                    fonts: dict[str, pygame.font.Font] | None = None) -> None:
    """Draw a rounded robot body with two side wheels and a heading arrow.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        pose: (x, y, theta) in m, m and rad
        color: RGB outline/arrow colour
        label: short text label such as "T" or "E"
        radius_m: robot body radius in metres
        label_side: "above" or "below" for the label position
        fonts: dict of fonts from create_fonts() (optional)
    Returns:
        None; draws onto the screen surface
    """
    x, y, theta = pose
    cx, cy = panel.world_to_screen(x, y)
    rvis = max(12.0, panel.metres_to_px(radius_m))
    ux, uy = math.cos(theta), -math.sin(theta)
    px, py = -uy, ux

    # Sharp angular chassis with a pointed nose so heading reads instantly.
    local = [
        (1.55 * rvis, 0.0),
        (0.55 * rvis, 0.82 * rvis),
        (-1.05 * rvis, 0.82 * rvis),
        (-1.05 * rvis, -0.82 * rvis),
        (0.55 * rvis, -0.82 * rvis),
    ]
    points = [_robot_point(cx, cy, ux, uy, px, py, lx, ly)
              for lx, ly in local]
    pygame.draw.polygon(screen, (34, 38, 46), points)
    pygame.draw.polygon(screen, color, points, 2)

    # Two sharp side wheels (one per driven wheel).
    for side in (-1, 1):
        wheel_y = side * (0.82 * rvis + 3.2)
        wheel = [
            (0.32 * rvis, wheel_y - 2.2),
            (-0.78 * rvis, wheel_y - 2.2),
            (-0.78 * rvis, wheel_y + 2.2),
            (0.32 * rvis, wheel_y + 2.2),
        ]
        wpts = [_robot_point(cx, cy, ux, uy, px, py, lx, ly)
                for lx, ly in wheel]
        pygame.draw.polygon(screen, color, wpts)

    # Centre heading arrow pointing to the nose.
    tail = _robot_point(cx, cy, ux, uy, px, py, -0.1 * rvis, 0)
    nose = _robot_point(cx, cy, ux, uy, px, py, 1.15 * rvis, 0)
    pygame.draw.line(screen, config.COL_TEXT, tail, nose, 2)
    head_left = _robot_point(cx, cy, ux, uy, px, py,
                             0.85 * rvis, 0.28 * rvis)
    head_right = _robot_point(cx, cy, ux, uy, px, py,
                              0.85 * rvis, -0.28 * rvis)
    pygame.draw.polygon(screen, config.COL_TEXT, [nose, head_left,
                                                   head_right])

    label_font = fonts["label"] if fonts else pygame.font.SysFont(None, 19,
                                                                  bold=True)
    if label_side == "above":
        pos = (cx, cy - rvis * 1.9)
        anchor = "midbottom"
    else:
        pos = (cx, cy + rvis * 1.9)
        anchor = "midtop"
    label_img = label_font.render(label, True, color)
    label_rect = label_img.get_rect(**{anchor: pos})
    back_rect = label_rect.inflate(8, 4)
    pygame.draw.rect(screen, (24, 26, 32), back_rect)
    screen.blit(label_img, label_rect)


def draw_trails(screen: pygame.Surface, panel: Panel,
                points: list[Point], color: tuple[int, int, int]) -> None:
    """Draw a pose trail as a connected polyline in world coordinates.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        points: list of (x, y) world positions in metres
        color: RGB line colour
    Returns:
        None; draws onto the screen surface
    """
    if not points or len(points) < 2:
        return
    screen_points = [panel.world_to_screen(x, y) for x, y in points]
    pygame.draw.lines(screen, color, False, screen_points, 2)


def draw_sensor_rays(screen: pygame.Surface, panel: Panel,
                     snap: dict[str, Any]) -> None:
    """Draw the range-sensor rays from the true pose to their hit points.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
    Returns:
        None; draws onto the screen surface
    """
    x, y, theta = snap["true_pose"]
    max_range = snap["params"]["max_range"]
    ox, oy = panel.world_to_screen(x, y)
    for rel_angle, dist in zip(snap["angles"], snap["ranges"]):
        angle = theta + rel_angle
        ex = x + math.cos(angle) * dist
        ey = y + math.sin(angle) * dist
        px, py = panel.world_to_screen(ex, ey)
        color = config.COL_RAY if dist < max_range - 1e-6 else (112, 108, 82)
        pygame.draw.line(screen, color, (ox, oy), (px, py), 1)


def draw_true_world(screen: pygame.Surface, panel: Panel,
                    snap: dict[str, Any],
                    fonts: dict[str, pygame.font.Font],
                    show_rays: bool = True,
                    trail: list[Point] | None = None) -> None:
    """Draw the left panel: TRUE WORLD (walls, obstacles, rays, true pose).

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
        show_rays: if True, overlay the sensor rays
        trail: optional list of true (x, y) positions for a trail
    Returns:
        None; draws onto the screen surface
    """
    draw_panel_frame(screen, panel, "TRUE WORLD", fonts)
    draw_axes_and_grid(screen, panel, fonts)
    draw_world_rects(screen, panel, snap["walls"], config.COL_WALL)
    draw_world_rects(screen, panel, snap["obstacles"], config.COL_OBSTACLE)
    if trail:
        draw_trails(screen, panel, trail, (60, 150, 95))
    if show_rays:
        draw_sensor_rays(screen, panel, snap)
    draw_markers(screen, panel, snap, fonts)
    draw_robot_pose(screen, panel, snap["true_pose"], config.COL_TRUE_POSE,
                    "T", snap["params"]["body_radius"], "below", fonts)


def draw_occupancy_cells(screen: pygame.Surface, panel: Panel,
                         snap: dict[str, Any],
                         show_unknown: bool = True) -> None:
    """Draw the robot's occupancy grid cells onto the map panel.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
        show_unknown: if True, draw unknown cells in their own colour
    Returns:
        None; draws onto the screen surface
    """
    cell = snap["params"]["cell"]
    cells = snap["map_cells"]
    cell_px = panel.metres_to_px(cell)
    draw_w = max(1, int(math.ceil(cell_px)))
    for row, row_cells in enumerate(cells):
        for col, state in enumerate(row_cells):
            if state == 0:
                if not show_unknown:
                    continue
                color = config.COL_UNKNOWN
            elif state == 1:
                color = config.COL_FREE
            else:
                color = config.COL_OCCUPIED
            left = int(round(panel.map_left + col * cell_px))
            top = int(round(panel.map_bottom - (row + 1) * cell_px))
            pygame.draw.rect(screen, color, (left, top, draw_w, draw_w))


def draw_path(screen: pygame.Surface, panel: Panel,
              snap: dict[str, Any]) -> None:
    """Draw the planned path and current target on the map panel.

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
    Returns:
        None; draws onto the screen surface
    """
    path = snap["path"]
    if not path:
        return
    cell = snap["params"]["cell"]
    points = []
    for row, col in path:
        wx = (col + 0.5) * cell
        wy = (row + 0.5) * cell
        points.append(panel.world_to_screen(wx, wy))
    if len(points) > 1:
        pygame.draw.lines(screen, config.COL_PATH, False, points, 3)
    for point in (points[0], points[-1]):
        pygame.draw.circle(screen, config.COL_PATH, point, 4)

    target = snap.get("target")
    if target is not None:
        tx, ty = panel.world_to_screen(*target)
        pygame.draw.circle(screen, config.COL_TARGET, (tx, ty), 6, 2)


def draw_robot_map(screen: pygame.Surface, panel: Panel,
                   snap: dict[str, Any],
                   fonts: dict[str, pygame.font.Font],
                   show_unknown: bool = True,
                   trail: list[Point] | None = None,
                   replan_flash: bool = False) -> None:
    """Draw the right panel: ROBOT'S MAP (grid, path, estimated pose).

    Inputs:
        screen: target pygame Surface
        panel: Panel geometry
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
        show_unknown: if True, draw unknown cells explicitly
        trail: optional list of estimated (x, y) positions for a trail
        replan_flash: if True, highlight that the path was just replanned
    Returns:
        None; draws onto the screen surface
    """
    draw_panel_frame(screen, panel, "ROBOT'S MAP", fonts)
    draw_axes_and_grid(screen, panel, fonts)
    draw_occupancy_cells(screen, panel, snap, show_unknown=show_unknown)
    draw_markers(screen, panel, snap, fonts)
    draw_path(screen, panel, snap)
    if trail:
        draw_trails(screen, panel, trail, (200, 130, 40))
    draw_robot_pose(screen, panel, snap["est_pose"], config.COL_EST_POSE,
                    "E", snap["params"]["body_radius"], "above", fonts)
    if replan_flash:
        pygame.draw.rect(screen, config.COL_SAFETY, panel.rect, 5,
                         border_radius=0)


def draw_glass_card(screen: pygame.Surface, rect: pygame.Rect,
                    source_offset: int = 230, blur_div: int = 10) -> None:
    """Blit a frosted-glass card: blurred backdrop, dark tint, rounded mask.

    Inputs:
        screen: target pygame Surface
        rect: pygame.Rect of the card on screen
        source_offset: how many pixels above the card to sample the backdrop
        blur_div: downscale divisor for the cheap blur
    Returns:
        None; draws the glass card onto the screen surface
    """
    src_y = max(0, rect.y - source_offset)
    src_h = min(rect.h, screen.get_height() - src_y)
    if src_h != rect.h:
        src_y = 0
    backdrop = screen.subsurface(
        pygame.Rect(rect.x, src_y, rect.w, rect.h)
    ).copy()
    small = pygame.transform.smoothscale(
        backdrop, (max(1, rect.w // blur_div), max(1, rect.h // blur_div)))
    blurred = pygame.transform.smoothscale(small, (rect.w, rect.h))
    tint = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
    tint.fill((16, 18, 24, 205))
    blurred.blit(tint, (0, 0))

    mask = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
    pygame.draw.rect(mask, (255, 255, 255, 255), mask.get_rect(),
                     border_radius=0)
    glass = pygame.Surface((rect.w, rect.h), pygame.SRCALPHA)
    glass.blit(blurred, (0, 0))
    glass.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
    pygame.draw.rect(glass, (170, 180, 200, 90), glass.get_rect(), 2,
                     border_radius=0)
    screen.blit(glass, rect.topleft)
    pygame.draw.rect(screen, config.COL_PATH,
                     (rect.x, rect.y, 4, rect.h))


def draw_badge(screen: pygame.Surface, text: str, font: pygame.font.Font,
               color: tuple[int, int, int],
               topright: tuple[int, int]) -> None:
    """Draw a small coloured status badge.

    Inputs:
        screen: target pygame Surface
        text: badge text
        font: pygame.font.Font
        color: RGB border/text colour
        topright: (x, y) top-right anchor in pixels
    Returns:
        None; draws onto the screen surface
    """
    label = font.render(text, True, color)
    w = label.get_width() + 18
    h = label.get_height() + 8
    rect = pygame.Rect(topright[0] - w, topright[1], w, h)
    pygame.draw.rect(screen, (28, 30, 38), rect, border_radius=0)
    pygame.draw.rect(screen, color, rect, 2, border_radius=0)
    screen.blit(label, label.get_rect(center=rect.center))


def draw_stat_tile(screen: pygame.Surface,
                   fonts: dict[str, pygame.font.Font], label: str, value: str,
                   value_color: tuple[int, int, int], x: int, y: int) -> None:
    """Draw one HUD stat tile: small uppercase label above a bold value.

    Inputs:
        screen: target pygame Surface
        fonts: dict of fonts from create_fonts()
        label: small uppercase label text
        value: main value text
        value_color: RGB colour for the value
        x, y: top-left pixel position of the tile
    Returns:
        None; draws onto the screen surface
    """
    draw_text(screen, label, fonts["stat_label"], config.COL_MUTED,
              (x, y), "topleft")
    draw_text(screen, value, fonts["stat_value"], value_color,
              (x, y + 17), "topleft")


def draw_inline_kv(screen: pygame.Surface, label: str, value: str,
                   fonts: dict[str, pygame.font.Font], x: int, y: int,
                   value_color: tuple[int, int, int]) -> int:
    """Draw a small label followed by a coloured value on one line.

    Inputs:
        screen: target pygame Surface
        label: small uppercase label text
        value: value text in the info font
        fonts: dict of fonts from create_fonts()
        x, y: top-left pixel position
        value_color: RGB colour for the value
    Returns:
        integer x coordinate just after the drawn value
    """
    lab = fonts["stat_label"].render(label, True, config.COL_MUTED)
    screen.blit(lab, (x, y + 3))
    x += lab.get_width() + 7
    val = fonts["hud_info"].render(value, True, value_color)
    screen.blit(val, (x, y))
    return x + val.get_width()


def draw_hud(screen: pygame.Surface, snap: dict[str, Any],
             fonts: dict[str, pygame.font.Font],
             replan_flash: bool = False) -> None:
    """Draw the sharp frosted-glass stats card with tiles and chain.

    Inputs:
        screen: target pygame Surface
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
        replan_flash: if True, show the replanning highlight badge
    Returns:
        None; draws onto the screen surface
    """
    hx, hy, hw, hh = config.GLASS_RECT
    rect = pygame.Rect(hx, hy, hw, hh)
    draw_glass_card(screen, rect)

    tp = snap["true_pose"]
    ep = snap["est_pose"]
    err = math.hypot(tp[0] - ep[0], tp[1] - ep[1])
    free, occupied, unknown = snap["map_counts"]
    left_x = hx + 24
    right_x = hx + hw - 24

    status_color = config.COL_TEXT
    if snap["status"] == "goal reached":
        status_color = config.COL_GOAL
    elif snap["status"] in ("no path", "timeout", "collision"):
        status_color = config.COL_SAFETY
    elif snap["status"] == "aborted":
        status_color = config.COL_MUTED
    if err < 0.10:
        err_color = config.COL_TRUE_POSE
    elif err < 0.30:
        err_color = config.COL_TARGET
    else:
        err_color = config.COL_SAFETY
    collision_color = (config.COL_SAFETY if snap["collisions"] > 0
                       else config.COL_TEXT)

    # Row 1: six stat tiles separated by thin dividers
    tiles = [
        ("SEED", str(snap["seed"]), config.COL_TEXT),
        ("TIME", f"{snap['time_s']:.2f} s", config.COL_TEXT),
        ("TICK", str(snap["tick"]), config.COL_TEXT),
        ("STATUS", snap["status"], status_color),
        ("COLLISIONS", str(snap["collisions"]), collision_color),
        ("DRIFT", f"{err:.3f} m", err_color),
    ]
    usable_w = hw - 48
    tile_w = usable_w / len(tiles)
    for i, (label, value, color) in enumerate(tiles):
        tx = int(left_x + i * tile_w)
        draw_stat_tile(screen, fonts, label, value, color, tx, hy + 9)
        if i > 0:
            dx = tx - 10
            pygame.draw.line(screen, (78, 84, 98), (dx, hy + 10),
                             (dx, hy + 46), 1)

    pygame.draw.line(screen, (78, 84, 98), (left_x, hy + 53),
                     (right_x, hy + 53), 1)

    # Row 2: kinematics chain as coloured segments
    y2 = hy + 61
    x = draw_inline_kv(
        screen, "DESIRED",
        f"v {fmt_number(snap['desired_v'])}   ω {fmt_number(snap['desired_omega'])}",
        fonts, left_x, y2, (140, 185, 255))
    arrow = fonts["hud_chain"].render("->", True, config.COL_MUTED)
    x += 10
    screen.blit(arrow, (x, y2))
    x += arrow.get_width() + 10
    x = draw_inline_kv(
        screen, "WHEELS",
        f"ωL {fmt_number(snap['omega_left'])}   ωR {fmt_number(snap['omega_right'])}",
        fonts, x, y2, config.COL_EST_POSE)
    x += 10
    screen.blit(arrow, (x, y2))
    x += arrow.get_width() + 10
    draw_inline_kv(
        screen, "FK",
        f"v {fmt_number(snap['fk_v'])}   ω {fmt_number(snap['fk_omega'])}",
        fonts, x, y2, config.COL_TRUE_POSE)

    badge_x = right_x
    if snap["replanned"] or replan_flash:
        label = fonts["hud_small"].render("REPLAN", True, config.COL_TARGET)
        badge_w = label.get_width() + 18
        draw_badge(screen, "REPLAN", fonts["hud_small"], config.COL_TARGET,
                   (badge_x, y2 - 4))
        badge_x -= badge_w + 8
    if snap["safety_fired"]:
        label = fonts["hud_small"].render("SAFETY STOP", True,
                                           config.COL_SAFETY)
        badge_w = label.get_width() + 18
        draw_badge(screen, "SAFETY STOP", fonts["hud_small"],
                   config.COL_SAFETY, (badge_x, y2 - 4))

    # Row 3: poses and map counts
    y3 = hy + 93
    x = draw_inline_kv(
        screen, "TRUE",
        f"({tp[0]:.2f}, {tp[1]:.2f}, {math.degrees(tp[2]):.0f}°)",
        fonts, left_x, y3, config.COL_TRUE_POSE)
    x += 28
    x = draw_inline_kv(
        screen, "EST",
        f"({ep[0]:.2f}, {ep[1]:.2f}, {math.degrees(ep[2]):.0f}°)",
        fonts, x, y3, config.COL_EST_POSE)
    x += 28
    draw_inline_kv(
        screen, "MAP",
        f"{free} free / {occupied} occ / {unknown} unk",
        fonts, x, y3, config.COL_TEXT)


def draw_end_banner(screen: pygame.Surface, snap: dict[str, Any],
                    fonts: dict[str, pygame.font.Font]) -> None:
    """Draw a compact centred banner when the run has ended.

    Inputs:
        screen: target pygame Surface
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
    Returns:
        None; draws onto the screen surface
    """
    if snap["status"] == "running":
        return
    labels = {
        "goal reached": "GOAL REACHED",
        "no path": "NO PATH",
        "timeout": "TIMEOUT",
        "collision": "COLLISION",
    }
    text = labels.get(snap["status"], snap["status"].upper())
    banner = pygame.Surface((460, 76), pygame.SRCALPHA)
    banner.fill((20, 22, 28, 228))
    pygame.draw.rect(banner, config.COL_SAFETY if snap["status"] in (
        "no path", "collision") else config.COL_GOAL, banner.get_rect(), 3,
        border_radius=0)
    draw_text(banner, text, fonts["title"], config.COL_TEXT,
              (230, 14), "midtop")
    draw_text(banner, "R: new run", fonts["small"], config.COL_MUTED,
              (230, 50), "midtop")
    screen.blit(banner, banner.get_rect(
        center=(config.WINDOW_W // 2, config.PANEL_TOP + config.PANEL_SIZE // 2)))


def timeline_track_rect() -> pygame.Rect:
    """Return the replay timeline track rectangle inside the glass HUD.

    Inputs:
        none (reads config.GLASS_RECT)
    Returns:
        pygame.Rect of the horizontal timeline track
    """
    hx, hy, hw, _hh = config.GLASS_RECT
    return pygame.Rect(hx + 24, hy + 118, hw - 48, 12)


def timeline_x_for_tick(tick: int, first_tick: int, last_tick: int,
                        track: pygame.Rect) -> int:
    """Convert a tick number to its x coordinate on the timeline track.

    Inputs:
        tick: tick number to place
        first_tick, last_tick: tick numbers at the ends of the track
        track: pygame.Rect of the timeline track
    Returns:
        integer x pixel coordinate
    """
    if last_tick <= first_tick:
        return track.x
    frac = (tick - first_tick) / (last_tick - first_tick)
    frac = max(0.0, min(1.0, frac))
    return int(round(track.x + frac * track.w))


def timeline_tick_from_x(x: float, first_tick: int, last_tick: int,
                         track: pygame.Rect) -> int:
    """Convert an x pixel coordinate on the timeline to a tick number.

    Inputs:
        x: pixel x coordinate
        first_tick, last_tick: tick numbers at the ends of the track
        track: pygame.Rect of the timeline track
    Returns:
        clamped integer tick number
    """
    if last_tick <= first_tick:
        return first_tick
    frac = (x - track.x) / max(1, track.w)
    frac = max(0.0, min(1.0, frac))
    return int(round(first_tick + frac * (last_tick - first_tick)))


def draw_timeline(screen: pygame.Surface,
                  fonts: dict[str, pygame.font.Font],
                  first_tick: int, last_tick: int, current_tick: int,
                  events: list[dict[str, Any]]) -> None:
    """Draw a scrubber timeline with event markers and current-tick handle.

    Inputs:
        screen: target pygame Surface
        fonts: dict of fonts from create_fonts()
        first_tick, last_tick: range of ticks on the track
        current_tick: tick number currently shown
        events: list of event dicts from the run file
    Returns:
        None; draws onto the screen surface
    """
    track = timeline_track_rect()
    pygame.draw.rect(screen, (48, 52, 62), track, border_radius=0)
    handle_x = timeline_x_for_tick(current_tick, first_tick, last_tick, track)
    filled_w = max(0, handle_x - track.x)
    if filled_w > 0:
        pygame.draw.rect(screen, config.COL_PATH,
                         (track.x, track.y, filled_w, track.h),
                         border_radius=0)
    marker_colors = {
        "planned": config.COL_PATH,
        "replan": config.COL_TARGET,
        "safety_stop": config.COL_SAFETY,
        "collision": config.COL_SAFETY,
        "goal_reached": config.COL_GOAL,
        "no_path": config.COL_SAFETY,
        "timeout": config.COL_SAFETY,
        "aborted": config.COL_MUTED,
    }
    for event in events:
        x = timeline_x_for_tick(event["tick"], first_tick, last_tick, track)
        color = marker_colors.get(event["type"], config.COL_MUTED)
        marker = pygame.Rect(x - 2, track.y - 4, 4, track.h + 8)
        pygame.draw.rect(screen, color, marker, border_radius=0)
    pygame.draw.circle(screen, config.COL_TEXT, (handle_x, track.centery), 7)
    pygame.draw.circle(screen, config.COL_BG, (handle_x, track.centery), 3)
    draw_text(screen, str(first_tick), fonts["small"], config.COL_MUTED,
              (track.x, track.bottom + 3), "topleft")
    draw_text(screen, str(last_tick), fonts["small"], config.COL_MUTED,
              (track.right, track.bottom + 3), "topright")


def draw_frame(screen: pygame.Surface, snap: dict[str, Any],
               fonts: dict[str, pygame.font.Font],
               show_rays: bool = True, show_unknown: bool = True,
               trails: dict[str, list[Point]] | None = None,
               replan_flash: bool = False) -> None:
    """Draw one complete frame: true world, robot map and glass HUD.

    Inputs:
        screen: target pygame Surface
        snap: snapshot dict from SimSession
        fonts: dict of fonts from create_fonts()
        show_rays: if True, overlay sensor rays
        show_unknown: if True, draw unknown cells on the map
        trails: optional dict {"true": [...], "est": [...]} of (x, y) points
        replan_flash: if True, highlight that the path was just replanned
    Returns:
        None; draws onto the screen surface (caller flips the display)
    """
    params = snap["params"]
    panel_w, panel_h = params["map_w"], params["map_h"]
    left = Panel(config.PANEL_LEFT_X, config.PANEL_TOP, config.PANEL_SIZE,
                 panel_w, panel_h, config.PANEL_PAD)
    right = Panel(config.PANEL_RIGHT_X, config.PANEL_TOP, config.PANEL_SIZE,
                  panel_w, panel_h, config.PANEL_PAD)
    screen.fill(config.COL_BG)
    trails = trails or {}
    draw_true_world(screen, left, snap, fonts, show_rays=show_rays,
                    trail=trails.get("true"))
    draw_robot_map(screen, right, snap, fonts, show_unknown=show_unknown,
                   trail=trails.get("est"), replan_flash=replan_flash)
    draw_hud(screen, snap, fonts, replan_flash=replan_flash)
    draw_end_banner(screen, snap, fonts)
