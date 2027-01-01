"""Pygame history screen: list saved runs, choose replay or rerun."""

import pygame

from runlog import list_saved_runs
from ui import theme


def run_history(screen: pygame.Surface,
                fonts: dict[str, pygame.font.Font]) -> tuple[str, str | None]:
    """Browse saved runs inside the app and choose one to replay.

    Inputs:
        screen: pygame display Surface
        fonts: dict of fonts from view.create_fonts()
    Returns:
        tuple (action, payload): ("replay", run_path) to watch a run,
        ("rerun", run_path) to rerun its saved parameters, ("form", None)
        when going back, or ("quit", None) on window close
    """
    import pygame
    from ui.view import draw_text

    entries = list_saved_runs()
    selected = 0
    scroll = 0
    clock = pygame.time.Clock()
    row_h = 84
    visible = 7
    row_x = 100
    row_w = 1080
    list_top = 110
    back_rect = pygame.Rect(490, 742, 300, 58)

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
                elif event.key == pygame.K_r and entries:
                    return "rerun", entries[selected]["path"]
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
                    rerun_rect = pygame.Rect(rect.right - 160,
                                             rect.y + (rect.height - 36) // 2,
                                             140, 36)
                    if rerun_rect.collidepoint(event.pos):
                        return "rerun", entries[index]["path"]
                    if rect.collidepoint(event.pos):
                        return "replay", entries[index]["path"]

        if entries:
            selected = max(0, min(len(entries) - 1, selected))
            if selected < scroll:
                scroll = selected
            elif selected >= scroll + visible:
                scroll = selected - visible + 1
            scroll = max(0, min(scroll, max(0, len(entries) - visible)))

        screen.fill(theme.COL_BG)
        draw_text(screen, "SAVED RUNS", fonts["title"], theme.COL_TEXT,
                  (theme.WINDOW_W // 2, 32), "midtop")
        if not entries:
            draw_text(screen, "No saved runs yet.", fonts["title"],
                      theme.COL_MUTED,
                      (theme.WINDOW_W // 2, 320), "center")
        for slot in range(visible):
            index = scroll + slot
            if index >= len(entries):
                break
            item = entries[index]
            rect = pygame.Rect(row_x, list_top + slot * row_h, row_w,
                               row_h - 10)
            selected_now = index == selected
            pygame.draw.rect(screen, theme.COL_PANEL_BG if not selected_now
                             else (46, 54, 68), rect, border_radius=0)
            pygame.draw.rect(screen, theme.COL_EST_POSE if selected_now
                             else theme.COL_GRID, rect,
                             3 if selected_now else 1, border_radius=0)
            line1 = (
                f"seed {item['seed']}   |   {item['status']}   |   "
                f"{item['ticks']} ticks   |   err {item['err']:.3f} m   |   "
                f"{item['events']} events   |   {item['collisions']} collisions"
            )
            draw_text(screen, line1, fonts["hud_bold"], theme.COL_TEXT,
                      (rect.x + 18, rect.y + 10), "topleft")
            line2 = f"{item['created']}    {item['filename']}"
            draw_text(screen, line2, fonts["hud_small"], theme.COL_MUTED,
                      (rect.x + 18, rect.y + 40), "topleft")
            rerun_rect = pygame.Rect(rect.right - 160,
                                     rect.y + (rect.height - 36) // 2,
                                     140, 36)
            pygame.draw.rect(screen, (34, 78, 52), rerun_rect,
                             border_radius=0)
            pygame.draw.rect(screen, theme.COL_TRUE_POSE, rerun_rect, 2,
                             border_radius=0)
            draw_text(screen, "RERUN", fonts["hud_bold"], theme.COL_TEXT,
                      rerun_rect.center, "center")

        pygame.draw.rect(screen, theme.COL_PANEL_BG, back_rect,
                         border_radius=0)
        pygame.draw.rect(screen, theme.COL_GRID, back_rect, 2,
                         border_radius=0)
        draw_text(screen, "BACK", fonts["hud_bold"], theme.COL_TEXT,
                  back_rect.center, "center")
        pygame.display.flip()
        clock.tick(theme.FPS)


# --------------------------------------------------------------------------
