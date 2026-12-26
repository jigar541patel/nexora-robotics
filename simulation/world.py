"""Nexora One indoor rover simulator. Run with python -m simulation.world."""
import math
import pygame as pg

from simulation.robot import Robot

WIDTH, HEIGHT = 1000, 800
FLOOR = pg.Rect(25, 85, 950, 650)
CRATES = [pg.Rect(x, y, w, h) for x, y, w, h in (
    (215, 245, 135, 85), (215, 330, 135, 85),
    (625, 240, 150, 100), (455, 490, 135, 85),
    (675, 490, 100, 85),
)]
ROUTE = [(875, 410), (875, 640), (125, 640), (125, 175), (875, 175)]
MINT = (83, 235, 194)
WHITE = (227, 238, 248)
MUTED = (153, 174, 195)


class World:
    def __init__(self):
        self.robot = Robot()
        self.robot.speed = 155  # pixels per second
        self.robot.set_position(500, 410)
        self.auto = True
        self.target = 0
        self.blocked = False
        self.paused = False

    def clear(self, x, y):
        r = self.robot.get_radius()
        if not (FLOOR.left + r <= x <= FLOOR.right - r and
                FLOOR.top + r <= y <= FLOOR.bottom - r):
            return False
        for box in CRATES:
            dx = max(box.left - x, 0, x - box.right)
            dy = max(box.top - y, 0, y - box.bottom)
            if dx*dx + dy*dy < r*r:
                return False
        return True

    def rejoin(self):
        bot = self.robot
        for i in sorted(range(len(ROUTE)), key=lambda i:
                        math.dist(bot.get_position(), ROUTE[i])):
            x, y = ROUTE[i]
            steps = max(1, math.ceil(math.dist(bot.get_position(), (x, y))))
            if all(self.clear(bot.x + (x - bot.x)*k/steps,
                              bot.y + (y - bot.y)*k/steps)
                   for k in range(1, steps+1)):
                self.target = i
                return

    def update(self, dt, drive=0, turn=0):
        if self.paused:
            return
        bot = self.robot
        self.blocked = False
        if drive or turn:
            self.auto = False
        step = 150 * dt
        distance = drive * bot.speed * dt
        if self.auto:
            x, y = ROUTE[self.target]
            dx, dy = x - bot.x, y - bot.y
            remaining = math.hypot(dx, dy)
            if remaining < 1:
                self.target = (self.target + 1) % len(ROUTE)
                return
            angle = math.degrees(math.atan2(dy, dx))
            delta = (angle - bot.direction + 180) % 360 - 180
            bot.turn_right(max(-step, min(step, delta)))
            if abs(delta) <= step:
                distance = min(remaining, bot.speed * dt)
        else:
            bot.turn_right(turn * step)
        # Short steps prevent crossing a wall during a slow frame.
        count = max(1, math.ceil(abs(distance) / 2))
        for _ in range(count):
            point = bot.point_ahead(distance / count)
            if not self.clear(*point):
                self.blocked = True
                break
            bot.set_position(*point)


def rover():
    # Draw at double resolution with the nose facing right.
    body = pg.Surface((144, 144), pg.SRCALPHA)
    def panel(color, rect, radius=4):
        pg.draw.rect(body, color, rect, border_radius=radius)

    panel('#111b24', (24, 36, 96, 72), 15)
    for y in (22, 98):
        for x in (32, 80):
            panel('#090e14', (x, y, 33, 24))
            for t in range(x+3, x+32, 6):
                panel('#3f4a53', (t, y+2, 3, 20), 1)
    panel('#728699', (25, 37, 94, 70), 14)
    panel('#e2e9ec', (26, 37, 91, 65), 12)
    panel('#233444', (96, 41, 19, 58), 7)
    for y in (46, 84):
        panel('#87efff', (111, y, 9, 12))
        panel('white', (115, y+2, 5, 8))
        panel('#fa693e', (24, y, 5, 12))
    for x in (36, 42, 48):
        panel('#48596b', (x, 54, 3, 34))
    for r, color in [(22, '#82919f'), (19, '#172532'), (14, '#3e5261'),
                     (11, '#101d2a'), (6, MINT)]:
        pg.draw.circle(body, color, (73, 70), r)
    panel('#0b1723', (99, 61, 10, 18))
    pg.draw.circle(body, '#59bff7', (104, 70), 4)
    return body


def render(screen, world, body, fonts):
    bot = world.robot
    screen.fill('#0f1823')
    def label(message, x, y, color=WHITE, size=0):
        screen.blit(fonts[size].render(message, True, color), (x, y))

    label('NEXORA  /  ONE', 26, 24, WHITE, 1)
    mode = 'PAUSED' if world.paused else 'PATROL' if world.auto else 'MANUAL'
    label(mode, 305, 30, MINT)
    label(f'X  {bot.x:03.0f}     Y  {bot.y:03.0f}     HDG  {round(bot.direction)%360:03}°', 621, 30)
    pg.draw.rect(screen, '#253341', FLOOR)
    for x in range(25, 975, 50):
        for y in range(85, 735, 50):
            pg.draw.rect(screen, '#303f4e', (x, y, 49, 49))
    pg.draw.rect(screen, '#718392', FLOOR, 4)
    for box in CRATES:
        pg.draw.rect(screen, '#162331', box.move(4, 6), border_radius=6)
        pg.draw.rect(screen, '#967041', box, border_radius=6)
        pg.draw.rect(screen, '#c9995e', box.inflate(-4, -8), border_radius=5)
        pg.draw.rect(screen, '#a87846', box.inflate(-20, -20), 3)
        for x in (box.left+20, box.right-26):
            pg.draw.rect(screen, '#45525c', (x, box.y, 6, box.h))
    if world.auto:
        pg.draw.lines(screen, '#498981', True, ROUTE, 2)
        for point in ROUTE:
            pg.draw.circle(screen, MINT, point, 5, 2)
    center = round(bot.x), round(bot.y)
    pg.draw.ellipse(screen, '#172330', (center[0]-25, center[1]-20, 56, 51))
    sprite = pg.transform.rotozoom(body, -bot.direction, 0.5)
    screen.blit(sprite, sprite.get_rect(center=center))
    if world.blocked:
        pg.draw.circle(screen, '#ff9955', center, bot.get_radius()+3, 2)
    label('WASD / Arrows   Drive       P   Patrol       Space   Pause       R   Reset       Esc   Exit', 30, 758, MUTED)


def main():
    pg.display.init()
    pg.font.init()
    screen = pg.display.set_mode((WIDTH, HEIGHT))
    pg.display.set_caption('Nexora One | Rover simulator')
    clock = pg.time.Clock()
    fonts = [pg.font.Font(None, size) for size in (26, 38)]
    body = rover()
    world = World()
    while True:
        dt = min(clock.tick(60) / 1000, 0.05)
        for event in pg.event.get():
            if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                pg.quit()
                return
            if event.type == pg.KEYDOWN:
                if event.key == pg.K_r:
                    world = World()
                elif event.key == pg.K_SPACE:
                    world.paused = not world.paused
                elif event.key == pg.K_p:
                    world.auto = not world.auto
                    if world.auto:
                        world.rejoin()
        keys = pg.key.get_pressed()
        drive = (keys[pg.K_w] or keys[pg.K_UP]) - (keys[pg.K_s] or keys[pg.K_DOWN])
        turn = (keys[pg.K_d] or keys[pg.K_RIGHT]) - (keys[pg.K_a] or keys[pg.K_LEFT])
        world.update(dt, drive, turn)
        render(screen, world, body, fonts)
        pg.display.flip()


if __name__ == '__main__':
    main()
