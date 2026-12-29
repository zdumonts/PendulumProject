"""A simple live window for the balancing cart-pole."""

from __future__ import annotations

import os

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

from math import cos, degrees, sin

import pygame

from .simulation import Simulation

WINDOW_SIZE = (980, 600)
FPS = 60

CARD_RECT = pygame.Rect(32, 108, 916, 374)
RESET_RECT = pygame.Rect(32, 508, 142, 48)

BACKGROUND = pygame.Color("#F2F5FA")
CARD = pygame.Color("#FFFFFF")
CARD_BORDER = pygame.Color("#E2E8F0")
CARD_SHADOW = pygame.Color("#DDE5F0")
TEXT = pygame.Color("#0F172A")
MUTED = pygame.Color("#64748B")
GUIDE = pygame.Color("#EEF2F7")
RAIL = pygame.Color("#CBD5E1")
RAIL_DARK = pygame.Color("#94A3B8")

CART = pygame.Color("#2563EB")
CART_HOVER = pygame.Color("#1D4ED8")
WHEEL = pygame.Color("#0F172A")
WHEEL_HUB = pygame.Color("#94A3B8")
ROD = pygame.Color("#F59E0B")
BOB = pygame.Color("#EA580C")
BOB_HIGHLIGHT = pygame.Color("#FDBA74")
PIVOT = pygame.Color("#0F172A")

GOOD_BG = pygame.Color("#DCFCE7")
GOOD_TEXT = pygame.Color("#166534")
GOOD_DOT = pygame.Color("#22C55E")
BAD_BG = pygame.Color("#FEE2E2")
BAD_TEXT = pygame.Color("#B91C1C")
BAD_DOT = pygame.Color("#EF4444")

CART_WIDTH = 84
CART_HEIGHT = 36
WHEEL_RADIUS = 8
BOB_RADIUS = 14


class PendulumApp:
    """Draw the simulation and handle the Reset button and the clock."""

    def __init__(self, simulation: Simulation | None = None) -> None:
        pygame.display.init()
        pygame.font.init()
        self.screen = pygame.display.set_mode(WINDOW_SIZE)
        pygame.display.set_caption("Inverted Pendulum")

        self.simulation = simulation or Simulation()
        self.clock = pygame.time.Clock()
        self.is_running = True
        self.mouse_pos = (-1, -1)

        self.title_font = pygame.font.Font(None, 46)
        self.subtitle_font = pygame.font.Font(None, 22)
        self.pill_font = pygame.font.Font(None, 21)
        self.metric_font = pygame.font.Font(None, 23)
        self.button_font = pygame.font.Font(None, 26)

    def run(self) -> None:
        """Run the window until the user closes it."""
        while self.is_running:
            # Limit the time step so a slow frame does not jump ahead.
            elapsed = min(self.clock.tick(FPS) / 1000.0, 0.05)
            self.handle_events()
            self.update(elapsed)
            self.draw()
            pygame.display.flip()
        pygame.quit()

    def handle_events(self) -> None:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.is_running = False
            elif event.type == pygame.MOUSEMOTION:
                self.mouse_pos = event.pos
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1 and RESET_RECT.collidepoint(event.pos):
                    self.reset()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    self.reset()
                elif event.key == pygame.K_ESCAPE:
                    self.is_running = False

    def reset(self) -> None:
        """Start again with a new small tilt."""
        self.simulation.reset()

    def update(self, elapsed: float) -> None:
        self.simulation.advance(elapsed)

    def draw(self) -> None:
        self.screen.fill(BACKGROUND)
        self._draw_header()
        self._draw_scene()
        self._draw_controls()

    def _draw_header(self) -> None:
        self._draw_text("Inverted Pendulum", self.title_font, TEXT, (36, 24))
        self._draw_text(
            "A cart moves on a track to keep the pendulum upright.",
            self.subtitle_font,
            MUTED,
            (38, 68),
        )

        if self.simulation.running:
            label = "Balancing"
            background, text_color, dot_color = GOOD_BG, GOOD_TEXT, GOOD_DOT
        else:
            label = f"{self.simulation.failure_reason} - press Reset"
            background, text_color, dot_color = BAD_BG, BAD_TEXT, BAD_DOT

        text_image = self.pill_font.render(label, True, text_color)
        pill = pygame.Rect(0, 0, text_image.get_width() + 48, 38)
        pill.topright = (CARD_RECT.right, 30)
        pygame.draw.rect(self.screen, background, pill, border_radius=19)
        pygame.draw.circle(self.screen, dot_color, (pill.left + 21, pill.centery), 5)
        text_top = pill.centery - text_image.get_height() // 2
        self.screen.blit(text_image, (pill.left + 34, text_top))

    def _draw_scene(self) -> None:
        width, height = CARD_RECT.size
        card = pygame.Surface((width, height), pygame.SRCALPHA)
        pygame.draw.rect(card, CARD, card.get_rect(), border_radius=22)

        state = self.simulation.state
        physics = self.simulation.physics

        rail_y = height - 64
        pivot_height = 48  # distance from the rail up to the rod mount
        center_x = width / 2

        # Scale so the full track and the full rod fit inside the card.
        horizontal_scale = (width - 2 * 76) / (2 * self.simulation.track_half_length)
        vertical_space = rail_y - pivot_height - 34 - BOB_RADIUS
        scale = min(horizontal_scale, vertical_space / physics.rod_length)

        # Faint guide line at the center of the track.
        for y in range(26, rail_y - 26, 18):
            pygame.draw.line(card, GUIDE, (center_x, y), (center_x, y + 9), 2)

        # Track, end stops and tick marks.
        track_half_px = self.simulation.track_half_length * scale
        track_left = center_x - track_half_px
        track_right = center_x + track_half_px
        rail_rect = pygame.Rect(track_left, rail_y - 4, track_half_px * 2, 8)
        pygame.draw.rect(card, RAIL, rail_rect, border_radius=4)
        for end_x in (track_left - 6, track_right + 6):
            pygame.draw.line(card, RAIL_DARK, (end_x, rail_y - 13), (end_x, rail_y + 11), 5)
        for tick_x in (track_left, center_x, track_right):
            pygame.draw.line(card, RAIL_DARK, (tick_x, rail_y + 12), (tick_x, rail_y + 18), 2)

        # Cart body and wheels.
        cart_x = center_x + state.x * scale
        body = pygame.Rect(
            0,
            rail_y - pivot_height,
            CART_WIDTH,
            CART_HEIGHT,
        )
        body.centerx = round(cart_x)
        pygame.draw.rect(card, CART, body, border_radius=11)
        wheel_y = rail_y - WHEEL_RADIUS
        for offset in (-22, 22):
            wheel_center = (round(cart_x + offset), wheel_y)
            pygame.draw.circle(card, WHEEL, wheel_center, WHEEL_RADIUS)
            pygame.draw.circle(card, WHEEL_HUB, wheel_center, 3)

        # Rod and bob. A positive angle leans to the right.
        pivot = (cart_x, rail_y - pivot_height)
        bob = (
            pivot[0] + physics.rod_length * sin(state.angle) * scale,
            pivot[1] - physics.rod_length * cos(state.angle) * scale,
        )
        pygame.draw.line(card, ROD, pivot, bob, 9)
        pygame.draw.circle(card, BOB, bob, BOB_RADIUS)
        pygame.draw.circle(
            card,
            BOB_HIGHLIGHT,
            (round(bob[0] - 4), round(bob[1] - 4)),
            4,
        )
        pygame.draw.circle(card, PIVOT, (round(pivot[0]), round(pivot[1])), 6)

        pygame.draw.rect(card, CARD_BORDER, card.get_rect(), width=1, border_radius=22)

        pygame.draw.rect(self.screen, CARD_SHADOW, CARD_RECT.move(0, 4), border_radius=22)
        self.screen.blit(card, CARD_RECT.topleft)

    def _draw_controls(self) -> None:
        hovered = RESET_RECT.collidepoint(self.mouse_pos)
        pygame.draw.rect(
            self.screen,
            CART_HOVER if hovered else CART,
            RESET_RECT,
            border_radius=14,
        )
        button_text = self.button_font.render("Reset", True, pygame.Color("#FFFFFF"))
        self.screen.blit(button_text, button_text.get_rect(center=RESET_RECT.center))

        state = self.simulation.state
        metrics = (
            f"Tilt {degrees(state.angle):+5.1f}\u00b0"
            f"    Cart {state.x:+.2f} m"
            f"    Force {self.simulation.force:+.1f} N"
        )
        self._draw_text(metrics, self.metric_font, MUTED, (CARD_RECT.right, 532), "midright")
        self._draw_text("Press R to reset", self.subtitle_font, MUTED, (192, 532), "midleft")

    def _draw_text(
        self,
        text: str,
        font: pygame.font.Font,
        color: pygame.Color,
        position: tuple[int, int],
        anchor: str = "topleft",
    ) -> pygame.Rect:
        image = font.render(text, True, color)
        rect = image.get_rect(**{anchor: position})
        self.screen.blit(image, rect)
        return rect


def main() -> None:
    """Open the live window."""
    try:
        app = PendulumApp()
    except pygame.error as error:
        raise SystemExit(f"Could not open a window: {error}") from error
    app.run()


if __name__ == "__main__":
    main()
