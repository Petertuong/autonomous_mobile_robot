"""Pygame replay viewer for a saved capstone run file."""

from __future__ import annotations

from typing import Any

import pygame

from ui import theme as config
from runlog import RunReplay, event_ticks, load_run
from ui.view import (
    create_fonts,
    draw_frame,
    draw_text,
    draw_timeline,
    timeline_tick_from_x,
    timeline_track_rect,
)


def _event_target_index(ticks: list[dict[str, Any]], current_index: int,
                        ev_ticks: list[int], direction: int) -> int:
    """Find the tick index of the previous or next event.

    Inputs:
        ticks: list of recorded tick rows
        current_index: current zero-based index into ticks
        ev_ticks: sorted event tick numbers
        direction: -1 for previous event, +1 for next event
    Returns:
        index into ticks of the target event, or current_index if none exists
    """
    if not ev_ticks:
        return current_index
    current_tick = ticks[current_index]["tick"]
    if direction < 0:
        targets = [t for t in ev_ticks if t < current_tick]
        target = targets[-1] if targets else None
    else:
        targets = [t for t in ev_ticks if t > current_tick]
        target = targets[0] if targets else None
    if target is None:
        return current_index
    for index, row in enumerate(ticks):
        if row["tick"] == target:
            return index
    return current_index


def _index_for_tick(tick_to_index: dict[int, int], tick: int,
                    count: int) -> int:
    """Map a tick number to the nearest available tick index.

    Inputs:
        tick_to_index: dict mapping tick number -> zero-based index
        tick: wanted tick number
        count: total number of recorded ticks
    Returns:
        integer index in [0, count - 1]
    """
    if tick in tick_to_index:
        return tick_to_index[tick]
    if not tick_to_index:
        return 0
    nearest = min(tick_to_index, key=lambda t: abs(t - tick))
    return tick_to_index[nearest]


def _scrub_to_x(x: float, ticks: list[dict[str, Any]],
                track: pygame.Rect, tick_to_index: dict[int, int]) -> int:
    """Convert a mouse x on the timeline track to a tick index.

    Inputs:
        x: mouse x pixel coordinate
        ticks: list of recorded tick rows
        track: timeline track pygame.Rect
        tick_to_index: dict mapping tick number -> zero-based index
    Returns:
        zero-based index into ticks
    """
    first = ticks[0]["tick"]
    last = ticks[-1]["tick"]
    tick = timeline_tick_from_x(x, first, last, track)
    return _index_for_tick(tick_to_index, tick, len(ticks))


def run_replay_session(screen: pygame.Surface,
                       fonts: dict[str, pygame.font.Font], path: str) -> str:
    """Run the replay viewer inside an existing pygame window.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from view.create_fonts()
        path: path to a run file written by RunRecorder.save()
    Returns:
        "back" when Escape is pressed, or "quit" when the window is closed
    """
    run = load_run(path)
    ticks = run.get("ticks", [])
    if not ticks:
        raise ValueError(f"run file has no ticks: {path}")
    replay = RunReplay(run)
    events = run.get("events", [])
    ev_ticks = event_ticks(run)
    tick_to_index = {row["tick"]: i for i, row in enumerate(ticks)}
    first_tick = ticks[0]["tick"]
    last_tick = ticks[-1]["tick"]

    pygame.key.set_repeat(250, 40)
    clock = pygame.time.Clock()
    index = 0
    playing = True
    show_trails = True
    show_rays = True
    show_unknown = True
    dragging = False

    while True:
        track = timeline_track_rect()
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return "quit"
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return "back"
                shift = bool(event.mod & pygame.KMOD_SHIFT)
                if event.key == pygame.K_SPACE:
                    if not playing and index >= len(ticks) - 1:
                        index = 0
                        playing = True
                    else:
                        playing = not playing
                elif event.key == pygame.K_LEFT:
                    playing = False
                    if shift:
                        index = _event_target_index(ticks, index, ev_ticks, -1)
                    else:
                        index = max(0, index - 1)
                elif event.key == pygame.K_RIGHT:
                    playing = False
                    if shift:
                        index = _event_target_index(ticks, index, ev_ticks, 1)
                    else:
                        index = min(len(ticks) - 1, index + 1)
                elif event.key == pygame.K_UP:
                    playing = False
                    target = ticks[index]["tick"] - 10
                    index = _index_for_tick(tick_to_index, target, len(ticks))
                elif event.key == pygame.K_DOWN:
                    playing = False
                    target = ticks[index]["tick"] + 10
                    index = _index_for_tick(tick_to_index, target, len(ticks))
                elif event.key == pygame.K_PAGEUP:
                    playing = False
                    target = ticks[index]["tick"] - 50
                    index = _index_for_tick(tick_to_index, target, len(ticks))
                elif event.key == pygame.K_PAGEDOWN:
                    playing = False
                    target = ticks[index]["tick"] + 50
                    index = _index_for_tick(tick_to_index, target, len(ticks))
                elif event.key == pygame.K_HOME:
                    playing = False
                    index = 0
                elif event.key == pygame.K_END:
                    playing = False
                    index = len(ticks) - 1
                elif event.key == pygame.K_1:
                    show_rays = not show_rays
                elif event.key == pygame.K_2:
                    show_trails = not show_trails
                elif event.key == pygame.K_3:
                    show_unknown = not show_unknown
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if track.inflate(0, 24).collidepoint(event.pos):
                    dragging = True
                    playing = False
                    index = _scrub_to_x(event.pos[0], ticks, track,
                                        tick_to_index)
            elif event.type == pygame.MOUSEMOTION and dragging:
                index = _scrub_to_x(event.pos[0], ticks, track, tick_to_index)
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                dragging = False
            elif event.type == pygame.MOUSEWHEEL:
                playing = False
                index = max(0, min(len(ticks) - 1, index - event.y))

        if playing and index < len(ticks) - 1:
            index += 1
            if index >= len(ticks) - 1:
                playing = False

        snap = replay.snapshot_at(index)
        trails = replay.trails_at(index) if show_trails else None
        draw_frame(screen, snap, fonts, show_rays=show_rays,
                   show_unknown=show_unknown, trails=trails,
                   replan_flash=bool(snap["replanned"]))
        draw_timeline(screen, fonts, first_tick, last_tick, snap["tick"],
                      events)
        marker = f"REPLAY {snap['tick']}/{last_tick}"
        draw_text(screen, marker, fonts["hud_bold"],
                  config.COL_TARGET if playing else config.COL_MUTED,
                  (16, 14), "topleft")
        draw_text(screen, "Esc: back", fonts["small"], config.COL_MUTED,
                  (config.WINDOW_W - 16, 16), "topright")
        pygame.display.flip()
        clock.tick(config.FPS)


def run_replay(path: str) -> None:
    """Open the standalone pygame replay viewer for a saved run file.

    Inputs:
        path: path to a run file written by RunRecorder.save()
    Returns:
        None; runs the viewer until Escape or the window is closed
    """
    pygame.init()
    screen = pygame.display.set_mode((config.WINDOW_W, config.WINDOW_H))
    pygame.display.set_caption(f"Replay - {path}")
    fonts = create_fonts()
    run_replay_session(screen, fonts, path)
    pygame.quit()
