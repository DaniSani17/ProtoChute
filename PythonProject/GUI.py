from ursina import *
import pybullet_data
import pybullet as p
import numpy as np
import time
import subprocess
import math

app = Ursina()



def start_pybullet():
    p.connect(p.GUI)
    WORLD_SCALE = 0.1
    p.setGravity(0, 0, -9.81 * WORLD_SCALE)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())

    class ParachutePhysics:
        def __init__(self, visual_shape, area, CD):
            self.visual_shape = visual_shape
            self.area = area
            self.CD = CD
            self.RHO = 1.225
            var = CD == 0
        def apply_drag(self):
            v = p.getBaseVelocity(self.visual_shape)[0]
            vx, vy, vz = v

            relative_v = (vx * vx + vy * vy + vz * vz) ** 0.5
            if relative_v < 0.01:
                return
            drag = 0.5 * self.RHO * self.CD * self.area * (relative_v ** 2)

            fz = -(vz / relative_v) * drag
            p.applyExternalForce(self.visual_shape, -1, [0, 0, fz], [0, 0, 2], p.LINK_FRAME)

    player = p.createVisualShape(p.GEOM_PLANE)
    player_collision = p.createCollisionShape(p.GEOM_PLANE)
    p.createMultiBody(0, player_collision, player)

    height_player = 3610
    sim_height_player = height_player * WORLD_SCALE

    height_cliff = 3600
    sim_height_cliff = height_cliff * WORLD_SCALE

    ground = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents = [1000, 1000, 0.5],
        rgbaColor = [0, 0, 0, 0],
    )
    collision_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents = [1000, 1000, 0.5])
    p.createMultiBody(
        baseMass = 0,
        baseCollisionShapeIndex = collision_shape,
        baseVisualShapeIndex = ground,
        basePosition=[0, 0, -0.5]
    )
    visual_shape = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents = [0.5, 0.5, 0.5],
        rgbaColor = [0, 0, 1, 1],
    )
    collision_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents = [0.5, 0.5, 0.5])
    p.createMultiBody(
        baseMass = 88,
        baseCollisionShapeIndex = collision_shape,
        baseVisualShapeIndex = visual_shape,
        basePosition=[0, 0, sim_height_player]
    )

    cliff_visual = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents = [10, 10, 0.5],
        rgbaColor = [0, 1, 0, 1],
    )
    collision_shape1 = p.createCollisionShape(p.GEOM_BOX, halfExtents = [10, 10, 0.5])
    p.createMultiBody(
        baseMass = 0,
        baseCollisionShapeIndex = collision_shape1,
        baseVisualShapeIndex = cliff_visual,
        basePosition=[0, 0, sim_height_cliff]
    )

    camera_distance = 8
    cam_yaw = 90
    cam_pitch = -60
    speed = 150
    UP = p.B3G_UP_ARROW
    DOWN = p.B3G_DOWN_ARROW
    LEFT = p.B3G_LEFT_ARROW
    RIGHT = p.B3G_RIGHT_ARROW

    protochute = ParachutePhysics(visual_shape, area = 20.0, CD = 1.2)
    ramair = ParachutePhysics(visual_shape, area = 20.0, CD = 1.8)
    cruciform = ParachutePhysics(visual_shape, area = 20.0, CD = 1.1)
    rogallo = ParachutePhysics(visual_shape, area = 20.0, CD = 1.4)
    parachute_deployed = False
    for _ in range(50000):
        def model1():
            protochute = ParachutePhysics(visual_shape, area=20.0, CD=1.2)
            ramair = ParachutePhysics(visual_shape, area=20.0, CD=1000.0)
            cruciform = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            rogallo = ParachutePhysics(visual_shape, area=20.0, CD=0.0)

        def model2():
            protochute = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            ramair = ParachutePhysics(visual_shape, area=20.0, CD=1.8)
            cruciform = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            rogallo = ParachutePhysics(visual_shape, area=20.0, CD=0.0)

        def model3():
            protochute = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            ramair = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            cruciform = ParachutePhysics(visual_shape, area=20.0, CD=1.1)
            rogallo = ParachutePhysics(visual_shape, area=20.0, CD=0.0)

        def model4():
            protochute = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            ramair = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            cruciform = ParachutePhysics(visual_shape, area=20.0, CD=0.0)
            rogallo = ParachutePhysics(visual_shape, area=20.0, CD=1.4)

        protochute_play.on_click = model1
        ramair_play.on_click = model2
        cruciform_play.on_click = model3
        reserve_play.on_click = model4

        contacts = p.getContactPoints(visual_shape, ground)

        if contacts:
            print("------Contact------")
            for c in contacts:
                time.sleep(1)
                print("CONTACT", c[5])
                print("Normal force", c[9])
                print("Normal direction", c[7])
                print("-----")
        events = p.getMouseEvents()

        keys = p.getKeyboardEvents()

        move_x = 0
        move_y = 0

        if p.B3G_SPACE in keys and keys[p.B3G_SPACE] & p.KEY_WAS_TRIGGERED:
            parachute_deployed = True
        pos, orn = p.getBasePositionAndOrientation(visual_shape)
        x, y, z = pos

        if parachute_deployed:
            protochute.apply_drag()
        if parachute_deployed:
            ramair.apply_drag()
        if parachute_deployed:
            cruciform.apply_drag()
        if parachute_deployed:
            rogallo.apply_drag()
        if UP in keys and keys[UP] & p.KEY_IS_DOWN:
            move_x = -speed
        if DOWN in keys and keys[DOWN] & p.KEY_IS_DOWN:
            move_x = speed
        if LEFT in keys and keys[LEFT] & p.KEY_IS_DOWN:
            move_y = -speed
        if RIGHT in keys and keys[RIGHT] & p.KEY_IS_DOWN:
            move_y = speed

        p.applyExternalForce(visual_shape, -1, [move_x, move_y, 0], [0, 0, 0], p.LINK_FRAME)
        p.changeDynamics(visual_shape, -1, lateralFriction = 0.7, angularDamping = 0.9)
        pos, orn = p.getBasePositionAndOrientation(visual_shape)
        p.resetDebugVisualizerCamera(camera_distance, cam_yaw, cam_pitch, pos)
        p.stepSimulation()
        time.sleep(1/1000)



window.fps_counter.enabled = True
window.exit_button.enabled = False
window.collider_counter.enabled = False
window.entity_counter.enabled = False

menu_screen = Entity(enabled = True, parent = camera.ui)
game_screen = Entity(enabled = False, parent = camera.ui)

Protochute = load_texture("protochute_select.png")
Protochute_select = load_texture("protochute_play.png")
Protochute_select_hover = load_texture("protochute_play_hover.png")
Ramair = load_texture("ramair_select.png")
Ramair_select = load_texture("ramair_play.png")
Ramair_select_hover = load_texture("ramair_play_hover.png")
Cruciform = load_texture("cruciform_select.png")
cruciform_select = load_texture("cruciform_play.png")
cruciform_select_hover = load_texture("cruciform_play_hover.png")
reserve = load_texture("reserve_select.png")
reserve_select = load_texture("reserve_play.png")
reserve_select_hover = load_texture("reserve_play_hover.png")
back_hovering = load_texture("back_hovering.png")
back_normal = load_texture("Back.png")
bg_texture = load_texture("Menu_Background.png")
Title = load_texture("Title.png")
play_normal = load_texture("Play.png")
play_hover = load_texture("Hover_Play.png")
quit_normal = load_texture("Quit.png")
quit_hover = load_texture("Hover_Quit.png")

select_play_height_fraction = 0.08
select_height_fraction = 0.35
back_height_fraction = 0.1
button_height_fraction = 0.08
title_height_fraction = 0.22
title_scale_y = title_height_fraction * 2
button_scale_y  = button_height_fraction * 2
back_scale_y = back_height_fraction * 2
select_scale_y = select_height_fraction * 2
select_play_scale_y = select_play_height_fraction * 2

select_play_aspect = Protochute_select.width / Protochute_select.width
select_aspect = Cruciform.width / Cruciform.height
back_aspect = back_normal.width / back_normal.height
play_aspect = play_normal.width / play_normal.height
quit_aspect = quit_normal.width / quit_normal.height
title_aspect = Title.width / Title.height

select_play_scale = (select_play_scale_y * select_play_aspect, select_play_scale_y)
select_scale = (select_scale_y * select_aspect, select_scale_y)
back_scale = (back_scale_y * back_aspect, back_scale_y)
title_scale = (title_scale_y * play_aspect, title_scale_y)
play_scale = (button_scale_y * play_aspect, button_scale_y)
quit_scale = (button_scale_y * quit_aspect, button_scale_y)

title_scale_x = title_scale_y * title_aspect
select_play_scale_x = select_play_scale_y * select_play_aspect * 1.5

bg = Entity(model = "quad",
    texture = bg_texture,
    scale = (window.aspect_ratio * 10.7, 10.7),
    position = (0, 0, 1),
    z = 0.5)
bg_scroll_speed = -0.03

title = Button(
    model = "quad",
    texture = Title,
    parent = menu_screen,
    scale = (title_scale_x, title_scale_y),
    disabled = True,
    position = (0, 0.2),
    color = color.white)

play = Button(
    model = "quad",
    texture = play_normal,
    parent = menu_screen,
    scale = play_scale,
    position = (0, -0.17),
    color = color.white
)

quit = Button(
    model = "quad",
    texture = quit_normal,
    parent = menu_screen,
    scale = quit_scale,
    position = (0, -0.35),
    color = color.white
)

back1 = Button(
    model = "quad",
    texture = "back.png",
    parent = game_screen,
    scale = back_scale,
    position = (-0.65, 0.45),
    color = color.white
)


protochutes = Button(
    model = "quad",
    texture = Protochute,
    disabled = True,
    scale = select_scale,
    parent = game_screen,
    position = (-0.55, 0),
    color = color.white
)

protochute_play = Button(
    model = "quad",
    texture = Protochute_select,
    scale = (select_play_scale_x, select_play_scale_y),
    parent = game_screen,
    position = (-0.55, -0.32),
    color = color.white,
    z = -0.01
)

ramairs = Button(
    model = "quad",
    texture = Ramair,
    disabled = True,
    scale = select_scale,
    parent = game_screen,
    position = (-0.185, 0),
    color = color.white
)

ramair_play = Button(
    model = "quad",
    texture = Ramair_select,
    scale = (select_play_scale_x, select_play_scale_y),
    parent = game_screen,
    position = (-0.185, -0.32),
    color = color.white,
    z = -0.01
)

Cruciform = Button(
    model = "quad",
    texture = Cruciform,
    disabled = True,
    scale = select_scale,
    parent = game_screen,
    position = (0.185, 0),
    color = color.white
)

cruciform_play = Button(
    model = "quad",
    texture = cruciform_select,
    scale = (select_play_scale_x, select_play_scale_y),
    parent = game_screen,
    position = (0.185, -0.32),
    color = color.white,
    z = -0.01
)

Reserve = Button(
    model = "quad",
    texture = reserve,
    disabled = True,
    scale = select_scale,
    parent = game_screen,
    position = (0.55, 0),
    color = color.white
)

reserve_play = Button(
    model = "quad",
    texture = reserve_select,
    scale = (select_play_scale_x, select_play_scale_y),
    parent = game_screen,
    position = (0.55, -0.32),
    color = color.white,
    z = -0.01
)

Ramairs = Entity(model = "Ramair.glb",
        scale = (0.013, 0.013, 0.013),
        position = (-0.19, 0.2, -1),
        parent = game_screen,
        enabled = False,
        color = color.azure
)

protochute_scale_original = protochute_play.scale
ramair_scale_original = ramair_play.scale
cruciform_scale_original = cruciform_play.scale
reserve_scale_original = reserve_play.scale
play_original = play.scale
quit_original = quit.scale
back_original = back1.scale

def quit_hovered():
    quit.texture = quit_hover
    quit.scale = quit_original * 1.05
def quit_exit():
    quit.texture = quit_normal
    quit.scale = quit_original

Protochutedisplay = Entity(model = "Protochute.glb",
        scale = (0.015, 0.015, 0.015),
        position = (-0.55, 0.2),
        parent = game_screen,
        disabled = True,
        color = color.azure)

Ramairdisplay = Entity(model = "Ramair.glb",
        scale = (0.013, 0.013, 0.013),
        position = (-0.19, 0.2, -1),
        parent = game_screen,
        disabled = True,
        color = color.azure
)

Cruciformdisplay = Entity(model = "Cruciform.glb",
        scale = (0.04, 0.04, 0.04),
        position = (0.13, -0.1),
        parent = game_screen,
        disabled = True,
        color = color.azure,
        z = -5)

Rogallodisplay = Entity(model = "Rogallo.glb",
        scale = (0.05, 0.05, 0.05),
        position = (0.55, 0.2),
        parent = game_screen,
        disabled = True,
        color = color.azure,
        z = -5)

def update():

    bg.texture_offset += Vec2(bg_scroll_speed * time.dt, 0)  # noqa

    if mouse.hovered_entity == back1:
        back1.texture = back_hovering
        back1.scale = back_original * 1.8
    else:
        back1.texture = back_normal
        back1.scale = back_original
    if mouse.hovered_entity == play:
        play.texture = play_hover
        play.scale = play_original * 1.05
    else:
        play.texture = play_normal
        play.scale = play_original
    if mouse.hovered_entity == reserve_play:
        reserve_play.texture = reserve_select_hover
        reserve_play.scale = reserve_scale_original * 1.05
        Rogallodisplay.rotation_y += time.dt * 100
    else:
        reserve_play.texture = reserve_select
        reserve_play.scale = reserve_scale_original
    if mouse.hovered_entity == cruciform_play:
        cruciform_play.texture = cruciform_select_hover
        cruciform_play.scale = cruciform_scale_original * 1.05
        Cruciformdisplay.rotation_y += 100 * time.dt
    else:
        cruciform_play.texture = cruciform_select
        cruciform_play.scale = cruciform_scale_original
    if mouse.hovered_entity == ramair_play:
        ramair_play.texture = Ramair_select_hover
        ramair_play.scale = ramair_scale_original * 1.05
        Ramairdisplay.rotation_y += 100 * time.dt
    else:
        ramair_play.texture = Ramair_select
        ramair_play.scale = ramair_scale_original
    if mouse.hovered_entity == protochute_play:
        protochute_play.texture = Protochute_select_hover
        protochute_play.scale = protochute_scale_original * 1.05
        Protochutedisplay.rotation_y += 100 * time.dt
    else:
        protochute_play.texture = Protochute_select
        protochute_play.scale = protochute_scale_original

def start_game():
    menu_screen.enabled = True
    game_screen.enabled = False
    bg.enabled = True

def select_parachute():
    menu_screen.enabled = False
    game_screen.enabled = True
    bg.enabled = True

def exit_game():
    application.quit()

def pybullet1():
    start_pybullet()

def pybullet2():
    start_pybullet()

def pybullet3():
    start_pybullet()

def pybullet4():
    start_pybullet()

protochute_play.on_click = pybullet1
ramair_play.on_click = pybullet2
cruciform_play.on_click = pybullet3
reserve_play.on_click = pybullet4
back1.on_click = start_game
play.on_click = select_parachute
quit.on_click = application.quit

quit.on_mouse_enter = quit_hovered
quit.on_mouse_exit = quit_exit

app.run()