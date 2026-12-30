from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, NeroFW
import time
cfg = create_agx_arm_config(robot=ArmModel.NERO, firmeware_version=NeroFW.DEFAULT, channel="can0")
robot = AgxArmFactory.create_arm(cfg)
end_effector = robot.init_effector(robot.OPTIONS.EFFECTOR.REVO2)
robot.connect()

# # 全部张开/归零
end_effector.position_ctrl()

while True:
    time.sleep(0.2)
    #end_effector.speed_ctrl(thumb_base=100)
    fs = end_effector.get_finger_spd()
    if fs is not None:
        print(fs.msg)
        print(fs.hz, fs.timestamp)
            