import math
import time
import rev
from navx import AHRS
import commands2
from constants import LauncherConstants

class LaunchetyLauncherSubsystem(commands2.Subsystem):
    def __init__(self):
        
        self.LoveL = rev.SparkMax(LauncherConstants.launch_launch_id, rev.SparkMax.MotorType.kBrushless)

    def set_speed(self, speed:float):
        
        self.LoveL.set(speed)

    def stop(self):
        
        self.LoveL.stopMotor()

class Shoot(commands2.Command):
    def __init__(self, launcher: 'Launcher', speed: float = 0.3):
        self.launcher = launcher
        self.speed = speed
        self.addRequirements(launcher)

    def initialize (self):

        print("Launching...")
        self.launcher.set_speed(self.speed) 

    def end(self, interrupted: bool):

        print("Stopping motors...")
        self.launcher.stop()

    def isFinished(self):
        return False