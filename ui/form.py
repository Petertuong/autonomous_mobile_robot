"""Pygame start form: seed/noise/obstacles fields and clickable setup map."""

from __future__ import annotations

import math

import pygame

import config
from core.grid import snap_and_clamp_point
from core.world import make_walls
from ui import theme
from ui.view import draw_axes_and_grid, draw_text, draw_world_rects


# Pygame start form
# --------------------------------------------------------------------------

FORM_FIELDS = ["seed", "noise_std", "obstacles"]

FIELD_LABELS = {
    "seed": "seed (int)",
    "noise_std": "encoder noise std",
    "obstacles": "obstacle count (int)",
}


class FormField:
    """One editable parameter field on the pygame start form."""

    def __init__(self, name: str, label: str, default: float | int,
                 rect: pygame.Rect) -> None:
        """Create a text field prefilled with its default value.

        Inputs:
            name: parameter key in config.DEFAULTS
            label: text shown above the field
            default: default numeric value
            rect: pygame.Rect of the text box
        Returns:
            None; stores the field's text, default and rectangle
        """
        self.name = name
        self.label = label
        self.default = default
        self.rect = rect
        self.text = str(default)

    def parse(self) -> float | int:
        """Validate and convert the field's text into a number.

        Inputs:
            none (reads self.text and self.default)
        Returns:
            int for int defaults, float otherwise; blank means the default
        Raises:
            ValueError: if the text is not a valid number or violates limits
        """
        raw = self.text.strip()
        if raw == "":
            return self.default
        try:
            value = int(raw) if isinstance(self.default, int) else float(raw)
        except ValueError:
            raise ValueError(f"{self.name}: not a valid number")
        if self.name in ("noise_std", "obstacles") and value < 0:
            raise ValueError(f"{self.name}: must be >= 0")
        if not math.isfinite(float(value)):
            raise ValueError(f"{self.name}: must be finite")
        return value


class StartForm:
    """Minimal setup form: seed, noise, obstacles plus a clickable map picker."""

    def __init__(self, screen: pygame.Surface,
                 fonts: dict[str, pygame.font.Font]) -> None:
        """Build the form with defaults and the start/goal map picker.

        Inputs:
            screen: pygame display Surface
            fonts: dict of fonts from view.create_fonts()
        Returns:
            None; creates the three fields, map panel, picker buttons and
            the Start/History buttons
        """
        import pygame
        from ui.view import Panel
        self.pygame = pygame
        self.screen = screen
        self.fonts = fonts
        self.defaults = dict(config.DEFAULTS)
        self.fields = []
        self.by_name = {}
        self.active_index = 0
        self.error = None
        self.error_field = None
        self.start_rect = pygame.Rect(300, 700, 260, 60)
        self.history_rect = pygame.Rect(620, 700, 260, 60)
        self.pick_mode = "start"
        self.start_point = (self.defaults["start_x"], self.defaults["start_y"])
        self.goal_point = (self.defaults["goal_x"], self.defaults["goal_y"])
        self.pick_start_rect = pygame.Rect(100, 446, 175, 46)
        self.pick_goal_rect = pygame.Rect(285, 446, 175, 46)
        self.map_panel = Panel(680, 100, 560, self.defaults["map_w"],
                               self.defaults["map_h"], 40)

        field_x = 100
        field_w = 360
        field_y = 160
        for name in FORM_FIELDS:
            rect = pygame.Rect(field_x, field_y, field_w, 40)
            field = FormField(name, FIELD_LABELS[name],
                              self.defaults[name], rect)
            self.fields.append(field)
            self.by_name[name] = field
            field_y += 90

    def active_field(self) -> FormField:
        """Return the field currently selected for keyboard editing.

        Inputs:
            none
        Returns:
            FormField object
        """
        return self.fields[self.active_index]

    def set_active(self, index: int) -> None:
        """Select a field by index, wrapping around the list.

        Inputs:
            index: desired field index (may be out of range)
        Returns:
            None; updates self.active_index
        """
        self.active_index = index % len(self.fields)

    def handle_key(self, event: pygame.event.Event) -> str | None:
        """Process one key-down event for editing or starting the run.

        Inputs:
            event: pygame KEYDOWN event
        Returns:
            "start" when a valid form was submitted, "history" when H or the
            History button was used, "quit" on Escape, otherwise None
        """
        pg = self.pygame
        key = event.key
        if key == pg.K_ESCAPE:
            return "quit"
        if key == pg.K_h:
            return "history"
        if key == pg.K_TAB:
            self.set_active(self.active_index + 1)
            return None
        if key in (pg.K_RETURN, pg.K_KP_ENTER):
            result = self.try_start()
            return "start" if result is not None else None
        field = self.active_field()
        if key == pg.K_BACKSPACE:
            field.text = field.text[:-1]
            self.error = None
            self.error_field = None
            return None
        ch = event.unicode
        if ch and ch in "0123456789.-+eE":
            if len(field.text) < 18:
                field.text += ch
            self.error = None
            self.error_field = None
        return None

    def handle_click(self, pos: tuple[int, int],
                     button: int = 1) -> str | None:
        """Handle a mouse click on fields, map picker, mode buttons or Start.

        Inputs:
            pos: (x, y) mouse position in pixels
            button: 1 for left click, 3 to reset a field to default
        Returns:
            "start" when the Start button was clicked with a valid form,
            "history" when the History button was clicked, otherwise None
        """
        pg = self.pygame
        for index, field in enumerate(self.fields):
            if field.rect.collidepoint(pos):
                self.set_active(index)
                if button == 3:
                    field.text = str(field.default)
                    self.error = None
                    self.error_field = None
                return None
        if button == 1 and self.history_rect.collidepoint(pos):
            return "history"
        if button == 1 and self.pick_start_rect.collidepoint(pos):
            self.pick_mode = "start"
            return None
        if button == 1 and self.pick_goal_rect.collidepoint(pos):
            self.pick_mode = "goal"
            return None
        if button == 1 and self.start_rect.collidepoint(pos):
            result = self.try_start()
            return "start" if result is not None else None
        if button == 1:
            panel = self.map_panel
            in_map = (panel.map_left <= pos[0] <= panel.map_right
                      and panel.map_top <= pos[1] <= panel.map_bottom)
            if in_map:
                wx, wy = panel.screen_to_world(pos[0], pos[1])
                point = snap_and_clamp_point(wx, wy, self.defaults)
                if self.pick_mode == "start":
                    self.start_point = point
                    self.pick_mode = "goal"
                else:
                    self.goal_point = point
        return None

    def try_start(self) -> dict[str, float | int] | None:
        """Validate the three fields and build the full parameter dict.

        Inputs:
            none
        Returns:
            params dict on success (including picked start/goal), or None
            when a field is invalid (self.error / self.error_field are set)
        """
        params = dict(self.defaults)
        for field in self.fields:
            try:
                params[field.name] = field.parse()
            except ValueError as exc:
                self.error = str(exc)
                self.error_field = field.name
                self.active_index = self.fields.index(field)
                return None
        params["start_x"], params["start_y"] = self.start_point
        params["start_theta"] = self.defaults["start_theta"]
        params["goal_x"], params["goal_y"] = self.goal_point
        self.error = None
        self.error_field = None
        return params

    def draw(self) -> None:
        """Draw the minimal setup form with seed/noise/obstacles and map.

        Inputs:
            none (uses self.screen and self.fonts)
        Returns:
            None; draws onto the screen surface
        """
        from ui.view import draw_axes_and_grid, draw_text, draw_world_rects
        from core.world import make_walls

        pg = self.pygame
        self.screen.fill(theme.COL_BG)
        title = "Collective Robotics Capstone"
        draw_text_py(self.screen, self.fonts, title, self.fonts["title"],
                     theme.COL_TEXT, (theme.WINDOW_W // 2, 28), "midtop")

        # Three editable parameters on the left
        for index, field in enumerate(self.fields):
            active = index == self.active_index
            is_error = field.name == self.error_field
            draw_text_py(self.screen, self.fonts, field.label,
                         self.fonts["body"], theme.COL_MUTED,
                         (field.rect.x, field.rect.y - 26), "topleft")
            border = theme.COL_GRID
            if active:
                border = theme.COL_EST_POSE
            if is_error:
                border = theme.COL_SAFETY
            pg.draw.rect(self.screen, theme.COL_HUD_BG, field.rect,
                         border_radius=0)
            pg.draw.rect(self.screen, border, field.rect, 2, border_radius=0)
            draw_text_py(self.screen, self.fonts, field.text,
                         self.fonts["body"], theme.COL_TEXT,
                         (field.rect.x + 12, field.rect.centery), "midleft")

        # Picker mode buttons
        for label, mode, rect in (
            ("SET START", "start", self.pick_start_rect),
            ("SET GOAL", "goal", self.pick_goal_rect),
        ):
            selected = self.pick_mode == mode
            fill = (52, 68, 86) if selected else theme.COL_PANEL_BG
            border = theme.COL_EST_POSE if selected else theme.COL_GRID
            pg.draw.rect(self.screen, fill, rect, border_radius=0)
            pg.draw.rect(self.screen, border, rect, 3 if selected else 1,
                         border_radius=0)
            draw_text_py(self.screen, self.fonts, label, self.fonts["hud_bold"],
                         theme.COL_TEXT if selected else theme.COL_MUTED,
                         rect.center, "center")

        sx, sy = self.start_point
        gx, gy = self.goal_point
        draw_text_py(self.screen, self.fonts,
                     f"Start  ({sx:.1f}, {sy:.1f})  theta 0",
                     self.fonts["body"], theme.COL_TRUE_POSE,
                     (100, 514), "topleft")
        draw_text_py(self.screen, self.fonts,
                     f"Goal   ({gx:.1f}, {gy:.1f})",
                     self.fonts["body"], theme.COL_EST_POSE,
                     (100, 546), "topleft")

        # Setup map picker (walls + Start/Goal only)
        panel = self.map_panel
        draw_text(self.screen, "SETUP MAP", self.fonts["title"],
                  theme.COL_TEXT, (panel.x0 + panel.size // 2,
                                    panel.y0 - 10), "midbottom")
        pg.draw.rect(self.screen, theme.COL_PANEL_BG, panel.rect,
                     border_radius=0)
        pg.draw.rect(self.screen, theme.COL_GRID, panel.rect, 2,
                     border_radius=0)
        draw_axes_and_grid(self.screen, panel, self.fonts)
        walls = make_walls(self.defaults["map_w"], self.defaults["map_h"],
                           self.defaults["wall_t"])
        draw_world_rects(self.screen, panel, walls, theme.COL_WALL)

        spx = panel.world_to_screen(sx, sy)
        gpx = panel.world_to_screen(gx, gy)
        pg.draw.circle(self.screen, theme.COL_START, spx, 9, 2)
        pg.draw.circle(self.screen, theme.COL_START, spx, 2)
        draw_text(self.screen, "S", self.fonts["label"], theme.COL_START,
                  (spx[0] + 12, spx[1] + 8), "topleft")
        pg.draw.circle(self.screen, theme.COL_GOAL, gpx, 9, 2)
        pg.draw.circle(self.screen, theme.COL_GOAL, gpx, 2)
        draw_text(self.screen, "G", self.fonts["label"], theme.COL_GOAL,
                  (gpx[0] + 12, gpx[1] + 8), "topleft")

        # Bottom action buttons
        pg.draw.rect(self.screen, (34, 78, 52), self.start_rect,
                     border_radius=0)
        pg.draw.rect(self.screen, theme.COL_TRUE_POSE, self.start_rect, 3,
                     border_radius=0)
        draw_text_py(self.screen, self.fonts, "START", self.fonts["title"],
                     theme.COL_TEXT, self.start_rect.center, "center")
        pg.draw.rect(self.screen, theme.COL_PANEL_BG, self.history_rect,
                     border_radius=0)
        pg.draw.rect(self.screen, theme.COL_EST_POSE, self.history_rect, 3,
                     border_radius=0)
        draw_text_py(self.screen, self.fonts, "HISTORY", self.fonts["title"],
                     theme.COL_TEXT, self.history_rect.center, "center")

        if self.error:
            draw_text_py(self.screen, self.fonts, self.error,
                         self.fonts["body"], theme.COL_SAFETY,
                         (theme.WINDOW_W // 2, 782), "midtop")


def draw_text_py(screen: pygame.Surface,
                 fonts: dict[str, pygame.font.Font], text: str,
                 font: pygame.font.Font, color: tuple[int, int, int],
                 pos: tuple[int, int], anchor: str = "topleft") -> None:
    """Draw text on the start form using the view text helper.

    Inputs:
        screen: pygame Surface
        fonts: dict of fonts (unused placeholder for symmetry)
        text: string to draw
        font: pygame.font.Font to use
        color: RGB tuple
        pos: (x, y) pixel position
        anchor: pygame.Rect alignment attribute
    Returns:
        None; blits the rendered text onto the screen
    """
    from ui.view import draw_text
    draw_text(screen, text, font, color, pos, anchor)


def run_form(screen: pygame.Surface,
             fonts: dict[str, pygame.font.Font]
             ) -> tuple[str, dict[str, float | int] | None]:
    """Run the interactive start form until the user starts or quits.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from view.create_fonts()
    Returns:
        tuple (action, payload): ("start", params) when a valid run starts,
        ("history", None) when History is chosen, or ("quit", None) when the
        window was closed or Escape was pressed
    """
    import pygame
    form = StartForm(screen, fonts)
    clock = pygame.time.Clock()
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return "quit", None
            if event.type == pygame.KEYDOWN:
                action = form.handle_key(event)
                if action == "quit":
                    return "quit", None
                if action == "history":
                    return "history", None
                if action == "start":
                    result = form.try_start()
                    if result is not None:
                        return "start", result
            elif event.type == pygame.MOUSEBUTTONDOWN:
                action = form.handle_click(event.pos, event.button)
                if action == "history":
                    return "history", None
                if action == "start":
                    result = form.try_start()
                    if result is not None:
                        return "start", result
        form.draw()
        pygame.display.flip()
        clock.tick(theme.FPS)
