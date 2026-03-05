"""
import commands2
import math
from subsystems.drivesubsystem import DriveSubsystem
from subsystems.limelight_camera import LimelightCamera
from wpimath.geometry import Rotation2d

class TurnToAprilTag(commands2.CommandBase):
    def __init__(self, drive, limelight, allow_translation: bool = False,
                 x_supplier=None, y_supplier=None,
                 max_tx_deg_for_finish: float = 1.0,
                 target_tag_id: int | None = None):
        super().__init__()
        self.robot_drive = drive
        self.ll = limelight
        self.allow_translation = allow_translation
        self.x_supplier = x_supplier
        self.y_supplier = y_supplier
        self.max_tx = max_tx_deg_for_finish
        self.target_tag_id = target_tag_id

        self.addRequirements(drive)

    def initialize(self):
        pass

    def execute(self):
        # Default to no translation unless enabled
        x = self.x_supplier() if (self.allow_translation and self.x_supplier) else 0.0
        y = self.y_supplier() if (self.allow_translation and self.y_supplier) else 0.0

        if not self.ll.has_target():
            # No target: don't spin wildly
            self.robot_drive.drive_2ok(0.0, 0.0, 0.0, True)
            return

        if self.target_tag_id is not None and self.ll.tid() != self.target_tag_id:
            # Seeing a tag, but not the one we want
            self.robot_drive.drive_2ok(0.0, 0.0, 0.0, True)
            return

        tx = self.ll.tx_deg()

        # IMPORTANT SIGN NOTE:
        # Usually, Limelight tx > 0 means target is to the RIGHT.
        # To turn toward it, your heading target should be current_heading + tx
        # If it turns the wrong way, change to current_heading - tx.
        current_heading = self.robot_drive.get_heading_odo().degrees()
        heading_target = current_heading + tx

        # Use your existing snap logic (includes small minimum output)
        self.robot_drive.snap_drive_targeting(x, y, heading_target)

    def isFinished(self) -> bool:
        if not self.ll.has_target():
            return False
        if self.target_tag_id is not None and self.ll.tid() != self.target_tag_id:
            return False
        return abs(self.ll.tx_deg()) <= self.max_tx

    def end(self, interrupted: bool):
        self.robot_drive.drive_2ok(0.0, 0.0, 0.0, True)
"""