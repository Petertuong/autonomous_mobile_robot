"""Pygame app loop and state machine: form, session, history, replay."""

import os
from typing import Any

import pygame

from core.flow import SimSession
from runlog import RunRecorder, load_run
from ui import theme
from ui.form import run_form
from ui.history import run_history
from ui.replay import run_replay_session
from ui.view import create_fonts, draw_frame


# Pygame app: session loop and frame drawing
# --------------------------------------------------------------------------

def draw_toast(screen: pygame.Surface,
               fonts: dict[str, pygame.font.Font], text: str) -> None:
    """Draw a small temporary notification at the top centre of the window.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from create_fonts()
        text: notification text such as "saved runs/run_....json"
    Returns:
        None; draws onto the screen surface
    """
    import pygame
    label = fonts["body"].render(text, True, theme.COL_TEXT)
    w = label.get_width() + 28
    h = label.get_height() + 14
    rect = pygame.Rect((theme.WINDOW_W - w) // 2, 12, w, h)
    card = pygame.Surface((w, h), pygame.SRCALPHA)
    card.fill((20, 22, 28, 228))
    pygame.draw.rect(card, theme.COL_TRUE_POSE, card.get_rect(), 1,
                     border_radius=0)
    screen.blit(card, rect.topleft)
    screen.blit(label, label.get_rect(center=rect.center))


def run_session(screen: pygame.Surface,
                fonts: dict[str, pygame.font.Font],
                params: dict[str, Any], save_runs: bool = True) -> str:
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
    from ui.view import draw_frame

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
                         fonts["hud_bold"], theme.COL_TARGET,
                         (theme.WINDOW_W // 2, theme.PANEL_TOP + 8),
                         "midtop")
        if toast_frames > 0 and toast_text:
            draw_toast(screen, fonts, toast_text)
            toast_frames -= 1
        pygame.display.flip()
        clock.tick(theme.FPS)


def run_pygame(params: dict[str, Any] | None = None,
               skip_form: bool = False, save_runs: bool = True) -> None:
    """Launch the pygame application: start form then a simulation session.

    Inputs:
        params: optional parameter dict to use instead of the form
        skip_form: if True, skip the form and start with params directly
        save_runs: if True, record and auto-save runs to runs/
    Returns:
        None; runs until the user closes the window or presses Escape
    """
    import pygame
    from ui.replay import run_replay_session
    from ui.view import create_fonts

    pygame.init()
    screen = pygame.display.set_mode((theme.WINDOW_W, theme.WINDOW_H))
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
            elif action == "rerun":
                try:
                    selected_params = dict(load_run(payload)["params"])
                    state = "session"
                except (OSError, ValueError, KeyError):
                    state = "history"
            else:
                state = "form"
        elif state == "replay":
            action = run_replay_session(screen, fonts, replay_path)
            if action == "quit":
                break
            state = "history"
    pygame.quit()


# --------------------------------------------------------------------------
