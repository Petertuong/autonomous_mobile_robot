"""Capstone entry point: pygame app (start form + simulation view) and CLI.

Run:
    .venv/bin/python main.py              # pygame app with start form
    .venv/bin/python main.py --defaults   # pygame app, skip form, defaults
    .venv/bin/python main.py --headless   # console run + summary
"""

import argparse
import math
import os

import config
from runlog import RunRecorder, list_saved_runs
from step import SimSession


# --------------------------------------------------------------------------
# Headless helpers (also used by tests)
# --------------------------------------------------------------------------

def ask_params(defaults):
    """Ask the user for every parameter; an empty answer keeps the default.

    Inputs:
        defaults: dict mapping parameter name -> default value
    Returns:
        dict mapping parameter name -> value entered (or default)
    """
    params = dict(defaults)
    print("Press Enter to accept the default shown in brackets.")
    for key, default in defaults.items():
        while True:
            raw = input(f"  {key} [{default}]: ").strip()
            if raw == "":
                break
            try:
                value = int(raw) if isinstance(default, int) else float(raw)
            except ValueError:
                print("  not a valid number, try again")
                continue
            params[key] = value
            break
    return params


def simulate(p, verbose=False):
    """Run the R1-R4 capstone loop until the goal, no path, or timeout.

    Inputs:
        p: parameter dict (see config.DEFAULTS)
        verbose: if True, print periodic progress and collision lines
    Returns:
        dict with keys: status, steps, time_s, true_pose, est_pose, pos_err,
        collisions, unknown, free, occupied, obstacles
    """
    session = SimSession(p)
    while session.active:
        session.step(verbose=verbose)
    return session.summary()


def print_summary(result, params):
    """Print the end-of-run summary produced by simulate()/SimSession.

    Inputs:
        result: summary dict from SimSession.summary()
        params: parameter dict (used only for the seed)
    Returns:
        None; prints to stdout
    """
    tp, ep = result["true_pose"], result["est_pose"]
    print("\n--- simulation summary ---")
    print(f"status      : {result['status']} after {result['steps']} ticks "
          f"({result['time_s']:.1f} s)")
    print(f"true pose   : ({tp[0]:.2f}, {tp[1]:.2f}, "
          f"{math.degrees(tp[2]):.0f} deg)")
    print(f"est pose    : ({ep[0]:.2f}, {ep[1]:.2f}, "
          f"{math.degrees(ep[2]):.0f} deg)")
    print(f"position err: {result['pos_err']:.3f} m")
    print(f"collisions  : {result['collisions']}")
    print(f"map cells   : {result['free']} free, {result['occupied']} occupied, "
          f"{result['unknown']} unknown")
    print(f"obstacles   : {result['obstacles']} (seed {params['seed']})")


# --------------------------------------------------------------------------
# Pygame start form
# --------------------------------------------------------------------------

FIELD_GROUPS = [
    ("Robot", ["wheel_r", "wheel_l", "body_radius", "noise_std", "dt",
               "seed", "lookahead"]),
    ("Map & start", ["map_w", "map_h", "cell", "margin", "start_x",
                     "start_y", "start_theta"]),
    ("Goal & controller", ["goal_x", "goal_y", "v_max", "omega_max",
                           "k_theta", "target_tol", "obstacles"]),
    ("Sensors", ["num_rays", "max_range", "wall_t"]),
]

FIELD_LABELS = {
    "wheel_r": "wheel radius r (m)",
    "wheel_l": "wheelbase L (m)",
    "body_radius": "body radius (m)",
    "noise_std": "encoder noise std",
    "dt": "dt (s)",
    "seed": "seed (int)",
    "lookahead": "lookahead (m)",
    "map_w": "map width (m)",
    "map_h": "map height (m)",
    "cell": "occupancy cell (m)",
    "margin": "inflation margin (m)",
    "start_x": "start x (m)",
    "start_y": "start y (m)",
    "start_theta": "start theta (rad)",
    "goal_x": "goal x (m)",
    "goal_y": "goal y (m)",
    "v_max": "max speed (m/s)",
    "omega_max": "max turn rate (rad/s)",
    "k_theta": "heading gain k_theta",
    "target_tol": "goal tolerance (m)",
    "obstacles": "obstacle count (int)",
    "num_rays": "sensor rays (int)",
    "max_range": "max range (m)",
    "wall_t": "wall thickness (m)",
}

POSITIVE_FIELDS = {
    "wheel_r", "wheel_l", "body_radius", "dt", "lookahead", "map_w",
    "map_h", "cell", "v_max", "omega_max", "k_theta", "target_tol",
    "num_rays", "max_range", "wall_t",
}
NONNEGATIVE_FIELDS = {"noise_std", "margin", "obstacles"}


class FormField:
    """One editable parameter field on the pygame start form."""

    def __init__(self, name, label, default, rect):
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

    def parse(self):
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
        if self.name in POSITIVE_FIELDS and value <= 0:
            raise ValueError(f"{self.name}: must be > 0")
        if self.name in NONNEGATIVE_FIELDS and value < 0:
            raise ValueError(f"{self.name}: must be >= 0")
        if self.name == "num_rays" and value < 1:
            raise ValueError(f"{self.name}: must be >= 1")
        if not math.isfinite(float(value)):
            raise ValueError(f"{self.name}: must be finite")
        return value


class StartForm:
    """The minimal in-window setup form: all parameters and Start."""

    def __init__(self, screen, fonts):
        """Build the form and prefill every field from config.DEFAULTS.

        Inputs:
            screen: pygame display Surface
            fonts: dict of fonts from view.create_fonts()
        Returns:
            None; creates fields and the Start button
        """
        import pygame
        self.pygame = pygame
        self.screen = screen
        self.fonts = fonts
        self.fields = []
        self.by_name = {}
        self.active_index = 0
        self.error = None
        self.error_field = None
        self.start_rect = pygame.Rect(360, 632, 260, 62)
        self.history_rect = pygame.Rect(660, 632, 260, 62)

        columns = [40, 350, 660, 970]
        col_width = 270
        top = 118
        for col_index, (group_title, names) in enumerate(FIELD_GROUPS):
            x = columns[col_index]
            y = top + 36
            for name in names:
                rect = pygame.Rect(x, y + 20, col_width, 32)
                field = FormField(name, FIELD_LABELS.get(name, name),
                                  config.DEFAULTS[name], rect)
                self.fields.append(field)
                self.by_name[name] = field
                y += 58

    def active_field(self):
        """Return the field currently selected for keyboard editing.

        Inputs:
            none
        Returns:
            FormField object
        """
        return self.fields[self.active_index]

    def set_active(self, index):
        """Select a field by index, wrapping around the list.

        Inputs:
            index: desired field index (may be out of range)
        Returns:
            None; updates self.active_index
        """
        self.active_index = index % len(self.fields)

    def handle_key(self, event):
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

    def handle_click(self, pos, button=1):
        """Handle a mouse click: focus/reset a field or press Start.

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
        if self.start_rect.collidepoint(pos):
            result = self.try_start()
            return "start" if result is not None else None
        return None

    def try_start(self):
        """Validate every field and build the parameter dict.

        Inputs:
            none
        Returns:
            params dict on success, or None when a field is invalid
            (self.error / self.error_field are set for display)
        """
        params = {}
        for field in self.fields:
            try:
                params[field.name] = field.parse()
            except ValueError as exc:
                self.error = str(exc)
                self.error_field = field.name
                self.active_index = self.fields.index(field)
                return None
        self.error = None
        self.error_field = None
        return params

    def draw(self):
        """Draw the minimal start form onto the screen.

        Inputs:
            none (uses self.screen and self.fonts)
        Returns:
            None; draws onto the screen surface
        """
        pg = self.pygame
        self.screen.fill(config.COL_BG)
        title = "Collective Robotics Capstone"
        draw_text_py(self.screen, self.fonts, title, self.fonts["title"],
                     config.COL_TEXT, (config.WINDOW_W // 2, 28), "midtop")
        draw_text_py(self.screen, self.fonts,
                     "Blank or unchanged = default",
                     self.fonts["body"], config.COL_MUTED,
                     (config.WINDOW_W // 2, 70), "midtop")

        columns = [40, 350, 660, 970]
        for col_index, (group_title, _names) in enumerate(FIELD_GROUPS):
            draw_text_py(self.screen, self.fonts, group_title,
                         self.fonts["hud_bold"], config.COL_TARGET,
                         (columns[col_index], 118), "topleft")

        for index, field in enumerate(self.fields):
            active = index == self.active_index
            is_error = field.name == self.error_field
            draw_text_py(self.screen, self.fonts, field.label,
                         self.fonts["small"], config.COL_MUTED,
                         (field.rect.x, field.rect.y - 21), "topleft")
            border = config.COL_GRID
            if active:
                border = config.COL_EST_POSE
            if is_error:
                border = config.COL_SAFETY
            pg.draw.rect(self.screen, config.COL_HUD_BG, field.rect,
                         border_radius=6)
            pg.draw.rect(self.screen, border, field.rect, 2, border_radius=6)
            draw_text_py(self.screen, self.fonts, field.text,
                         self.fonts["body"], config.COL_TEXT,
                         (field.rect.x + 10, field.rect.centery), "midleft")

        pg.draw.rect(self.screen, (34, 78, 52), self.start_rect,
                     border_radius=10)
        pg.draw.rect(self.screen, config.COL_TRUE_POSE, self.start_rect, 3,
                     border_radius=10)
        draw_text_py(self.screen, self.fonts, "START", self.fonts["title"],
                     config.COL_TEXT, self.start_rect.center, "center")
        pg.draw.rect(self.screen, config.COL_PANEL_BG, self.history_rect,
                     border_radius=10)
        pg.draw.rect(self.screen, config.COL_EST_POSE, self.history_rect, 3,
                     border_radius=10)
        draw_text_py(self.screen, self.fonts, "HISTORY", self.fonts["title"],
                     config.COL_TEXT, self.history_rect.center, "center")

        if self.error:
            draw_text_py(self.screen, self.fonts, self.error,
                         self.fonts["body"], config.COL_SAFETY,
                         (config.WINDOW_W // 2, 712), "midtop")


def draw_text_py(screen, fonts, text, font, color, pos, anchor="topleft"):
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
    from view import draw_text
    draw_text(screen, text, font, color, pos, anchor)


def run_form(screen, fonts):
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
        clock.tick(config.FPS)


def run_history(screen, fonts):
    """Browse saved runs inside the app and choose one to replay.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from view.create_fonts()
    Returns:
        tuple (action, payload): ("replay", run_path) when a run is chosen,
        ("form", None) when going back, or ("quit", None) on window close
    """
    import pygame
    from view import draw_text

    entries = list_saved_runs()
    selected = 0
    scroll = 0
    clock = pygame.time.Clock()
    row_h = 76
    visible = 6
    row_x = 140
    row_w = 1000
    list_top = 118
    back_rect = pygame.Rect(490, 650, 300, 58)

    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return "quit", None
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return "form", None
                if event.key == pygame.K_UP and entries:
                    selected = max(0, selected - 1)
                elif event.key == pygame.K_DOWN and entries:
                    selected = min(len(entries) - 1, selected + 1)
                elif (event.key in (pygame.K_RETURN, pygame.K_KP_ENTER)
                      and entries):
                    return "replay", entries[selected]["path"]
            elif event.type == pygame.MOUSEWHEEL and entries:
                selected = max(0, min(len(entries) - 1,
                                      selected - event.y))
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if back_rect.collidepoint(event.pos):
                    return "form", None
                for slot in range(visible):
                    index = scroll + slot
                    if index >= len(entries):
                        break
                    rect = pygame.Rect(row_x, list_top + slot * row_h,
                                       row_w, row_h - 10)
                    if rect.collidepoint(event.pos):
                        return "replay", entries[index]["path"]

        if entries:
            selected = max(0, min(len(entries) - 1, selected))
            if selected < scroll:
                scroll = selected
            elif selected >= scroll + visible:
                scroll = selected - visible + 1
            scroll = max(0, min(scroll, max(0, len(entries) - visible)))

        screen.fill(config.COL_BG)
        draw_text(screen, "SAVED RUNS", fonts["title"], config.COL_TEXT,
                  (config.WINDOW_W // 2, 32), "midtop")
        if not entries:
            draw_text(screen, "No saved runs yet.", fonts["title"],
                      config.COL_MUTED,
                      (config.WINDOW_W // 2, 320), "center")
        for slot in range(visible):
            index = scroll + slot
            if index >= len(entries):
                break
            item = entries[index]
            rect = pygame.Rect(row_x, list_top + slot * row_h, row_w,
                               row_h - 10)
            selected_now = index == selected
            pygame.draw.rect(screen, config.COL_PANEL_BG if not selected_now
                             else (46, 54, 68), rect, border_radius=8)
            pygame.draw.rect(screen, config.COL_EST_POSE if selected_now
                             else config.COL_GRID, rect,
                             3 if selected_now else 1, border_radius=8)
            line1 = (
                f"seed {item['seed']}   |   {item['status']}   |   "
                f"{item['ticks']} ticks   |   err {item['err']:.3f} m   |   "
                f"{item['events']} events   |   {item['collisions']} collisions"
            )
            draw_text(screen, line1, fonts["hud_bold"], config.COL_TEXT,
                      (rect.x + 18, rect.y + 10), "topleft")
            line2 = f"{item['created']}    {item['filename']}"
            draw_text(screen, line2, fonts["hud_small"], config.COL_MUTED,
                      (rect.x + 18, rect.y + 40), "topleft")

        pygame.draw.rect(screen, config.COL_PANEL_BG, back_rect,
                         border_radius=10)
        pygame.draw.rect(screen, config.COL_GRID, back_rect, 2,
                         border_radius=10)
        draw_text(screen, "BACK", fonts["hud_bold"], config.COL_TEXT,
                  back_rect.center, "center")
        pygame.display.flip()
        clock.tick(config.FPS)


# --------------------------------------------------------------------------
# Pygame app: session loop and frame drawing
# --------------------------------------------------------------------------

def draw_toast(screen, fonts, text):
    """Draw a small temporary notification at the top centre of the window.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from create_fonts()
        text: notification text such as "saved runs/run_....json"
    Returns:
        None; draws onto the screen surface
    """
    import pygame
    label = fonts["body"].render(text, True, config.COL_TEXT)
    w = label.get_width() + 28
    h = label.get_height() + 14
    rect = pygame.Rect((config.WINDOW_W - w) // 2, 12, w, h)
    card = pygame.Surface((w, h), pygame.SRCALPHA)
    card.fill((20, 22, 28, 228))
    pygame.draw.rect(card, config.COL_TRUE_POSE, card.get_rect(), 1,
                     border_radius=12)
    screen.blit(card, rect.topleft)
    screen.blit(label, label.get_rect(center=rect.center))


def run_session(screen, fonts, params, save_runs=True):
    """Run one autonomous session in pygame until the user presses R/quit.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from view.create_fonts()
        params: parameter dict for SimSession
        save_runs: if True, record the run and auto-save on end/abort/S
    Returns:
        "form" when the user pressed R (back to the form), or "quit" when the
        window was closed or Escape was pressed
    """
    import pygame
    from view import draw_frame

    session = SimSession(params)
    snap = session.snapshot()
    recorder = RunRecorder(params, session.angles) if save_runs else None
    clock = pygame.time.Clock()
    trails = {"true": [], "est": []}
    paused = False
    show_rays = True
    show_unknown = True
    show_trails = True
    replan_flash = 0
    saved_final = False
    toast_text = None
    toast_frames = 0

    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                if recorder and recorder.ticks and not saved_final:
                    recorder.mark_aborted()
                    recorder.save()
                return "quit"
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    if recorder and recorder.ticks and not saved_final:
                        recorder.mark_aborted()
                        recorder.save()
                    return "quit"
                if event.key == pygame.K_r:
                    if recorder and recorder.ticks and not saved_final:
                        recorder.mark_aborted()
                        recorder.save()
                    return "form"
                if event.key == pygame.K_s and recorder:
                    path = recorder.save()
                    toast_text = f"saved {os.path.basename(path)}"
                    toast_frames = 90
                if event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_1:
                    show_rays = not show_rays
                elif event.key == pygame.K_2:
                    show_trails = not show_trails
                elif event.key == pygame.K_3:
                    show_unknown = not show_unknown

        if not paused and session.active:
            snap = session.step()
            if recorder:
                recorder.record(snap)
            if show_trails:
                trails["true"].append((snap["true_pose"][0],
                                       snap["true_pose"][1]))
                trails["est"].append((snap["est_pose"][0],
                                      snap["est_pose"][1]))
                if len(trails["true"]) > 5000:
                    trails["true"] = trails["true"][-5000:]
                    trails["est"] = trails["est"][-5000:]
            if snap["replanned"]:
                replan_flash = 24
            if (recorder and snap["status"] != "running"
                    and not saved_final):
                path = recorder.save()
                saved_final = True
                toast_text = f"saved {os.path.basename(path)}"
                toast_frames = 120

        if replan_flash > 0:
            replan_flash -= 1

        draw_frame(
            screen, snap, fonts,
            show_rays=show_rays,
            show_unknown=show_unknown,
            trails=trails if show_trails else None,
            replan_flash=replan_flash > 0,
        )
        if paused:
            draw_text_py(screen, fonts, "PAUSED",
                         fonts["hud_bold"], config.COL_TARGET,
                         (config.WINDOW_W // 2, config.PANEL_TOP + 8),
                         "midtop")
        if toast_frames > 0 and toast_text:
            draw_toast(screen, fonts, toast_text)
            toast_frames -= 1
        pygame.display.flip()
        clock.tick(config.FPS)


def run_pygame(params=None, skip_form=False, save_runs=True):
    """Launch the pygame application: start form then a simulation session.

    Inputs:
        params: optional parameter dict to use instead of the form
        skip_form: if True, skip the form and start with params directly
        save_runs: if True, record and auto-save runs to runs/
    Returns:
        None; runs until the user closes the window or presses Escape
    """
    import pygame
    from replay import run_replay_session
    from view import create_fonts

    pygame.init()
    screen = pygame.display.set_mode((config.WINDOW_W, config.WINDOW_H))
    pygame.display.set_caption("Collective Robotics Capstone")
    fonts = create_fonts()

    state = "form"
    selected_params = None
    replay_path = None
    if skip_form and params is not None:
        selected_params = dict(params)
        state = "session"

    while True:
        if state == "form":
            action, payload = run_form(screen, fonts)
            if action == "quit":
                break
            if action == "start":
                selected_params = payload
                state = "session"
            else:
                state = "history"
        elif state == "session":
            action = run_session(screen, fonts, selected_params,
                                 save_runs=save_runs)
            if action == "quit":
                break
            state = "form"
        elif state == "history":
            action, payload = run_history(screen, fonts)
            if action == "quit":
                break
            if action == "replay":
                replay_path = payload
                state = "replay"
            else:
                state = "form"
        elif state == "replay":
            action = run_replay_session(screen, fonts, replay_path)
            if action == "quit":
                break
            state = "history"
    pygame.quit()


# --------------------------------------------------------------------------
# Entry point
# --------------------------------------------------------------------------

def main():
    """Parse CLI flags and launch either the pygame app or the headless run.

    Inputs:
        command-line flags --headless, --defaults and --verbose
    Returns:
        None; starts the pygame app or prints the headless summary
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true",
                        help="run in the console without pygame")
    parser.add_argument("--defaults", action="store_true",
                        help="skip the parameter form / use defaults")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--replay", default=None,
                        help="open the replay viewer for a saved run JSON")
    parser.add_argument("--no-save", action="store_true",
                        help="disable auto-saving runs to runs/")
    args = parser.parse_args()

    if args.replay:
        from replay import run_replay
        run_replay(args.replay)
        return

    if args.headless:
        params = (dict(config.DEFAULTS) if args.defaults
                  else ask_params(config.DEFAULTS))
        result = simulate(params, verbose=args.verbose)
        print_summary(result, params)
        return

    params = dict(config.DEFAULTS) if args.defaults else None
    run_pygame(params=params, skip_form=args.defaults,
               save_runs=not args.no_save)


if __name__ == "__main__":
    main()
