# gui_node.py
# ROS2 node for the GUI.
# Publishes user commands to the 'gui2ard' topic, which serial_node
# subscribes to and forwards to the Arduino Mega via serial.
#
# Command format published to 'gui2ard':
#   "1\n" through "7\n"                     -> Setup page single-action commands
#   "8,<cycles>,<speed>,<final_deg>\n"      -> Forward needle drive
#   "9,<cycles>,<speed>,<final_deg>\n"      -> Backward needle drive
#   "S"                                     -> Stop current task (no newline)
#
# <final_deg> is the screw rotation (0-719) for a trailing partial cycle,
# used when the user drives by total insertion distance instead of a whole
# cycle count. 0 means no partial cycle.

import rclpy
from rclpy.node import Node
from functools import partial
from std_msgs.msg import String


class GuiNode(Node):
    def __init__(self, ui):
        super().__init__('gui_node')
        self.ui = ui

        # Publishes commands to serial_node via 'gui2ard' topic
        self.gui_publisher = self.create_publisher(String, 'gui2ard', 10)

        # Needle geometry: one screw turn (360 deg) advances the needle
        # exactly 1/12 inch. Each drive cycle turns the screw
        # screw_turns_per_cycle times per extend/contract. This MUST match
        # screwTurnsPerCycle in gui_controlled_spine_robot.ino.
        screw_turns_per_cycle = 2
        self.needle_distance_per_cycle = screw_turns_per_cycle * 25.4 / 12.0  # 4.2333... mm
        self.screw_degrees_per_cycle = screw_turns_per_cycle * 360.0          # 720 deg

        self._wire_buttons()
        self._wire_spinboxes()
        self._init_ui_state()

    # ------------------------------------------------------------------
    # Wiring
    # ------------------------------------------------------------------

    def _wire_buttons(self):
        ui = self.ui

        # Page 2: Setup
        ui.p2_TopClampBtnTighten.clicked.connect( partial(self.setup_callback, 1))
        ui.p2_TopClampBtnRelease.clicked.connect( partial(self.setup_callback, 2))
        ui.p2_BotClampBtnTighten.clicked.connect( partial(self.setup_callback, 3))
        ui.p2_BotClampBtnRelease.clicked.connect( partial(self.setup_callback, 4))
        ui.p2_ScrewBtnContract.clicked.connect(   partial(self.setup_callback, 5))
        ui.p2_ScrewBtnExtend.clicked.connect(     partial(self.setup_callback, 6))
        ui.p2_BtnReleaseAllClamps.clicked.connect(partial(self.setup_callback, 7))
        ui.p2_StopWgtBtn.clicked.connect(self.stop_pub_callback)

        # Page 3: Forward Needle Drive
        ui.p3_BtnTaskRun.clicked.connect(partial(self.drive_callback, 8))
        ui.p3_StopWgtBtn.clicked.connect(self.stop_pub_callback)

        # Page 4: Backward Needle Drive
        ui.p4_BtnTaskRun.clicked.connect(partial(self.drive_callback, 9))
        ui.p4_StopWgtBtn.clicked.connect(self.stop_pub_callback)

    def _wire_spinboxes(self):
        # Update the mm / cycle readouts when any drive input changes
        self.ui.p3_CyclesSpinBox.valueChanged.connect(self._update_needle_distance)
        self.ui.p4_CyclesSpinBox.valueChanged.connect(self._update_needle_distance)
        self.ui.p3_InsertionSpinBox.valueChanged.connect(self._update_needle_distance)
        self.ui.p4_InsertionSpinBox.valueChanged.connect(self._update_needle_distance)

        # Swap the active input when the drive-mode radio changes
        self.ui.p3_CyclesRadio.toggled.connect(self._update_mode)
        self.ui.p4_CyclesRadio.toggled.connect(self._update_mode)

    def _init_ui_state(self):
        """Set initial UI state: hide all task-running indicators."""
        self.ui.p2_LblTaskRunning.hide()
        self.ui.p3_LblTaskRunning.hide()
        self.ui.p3_LblTaskRunningUpdate.hide()
        self.ui.p4_LblTaskRunning.hide()
        self.ui.p4_LblTaskRunningUpdate.hide()
        self._update_mode()
        self._update_needle_distance()

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def setup_callback(self, case):
        """Publish a single-action setup command (cases 1-7) to the Arduino."""
        msg = String()
        msg.data = f"{case}\n"
        self.gui_publisher.publish(msg)
        self.get_logger().info(f"Publishing: {msg.data.strip()}")

        # Lock UI while task runs
        self.ui.selectFunctionComboBox.setEnabled(False)
        self.ui.p2_TopClampBtnTighten.setEnabled(False)
        self.ui.p2_TopClampBtnRelease.setEnabled(False)
        self.ui.p2_BotClampBtnTighten.setEnabled(False)
        self.ui.p2_BotClampBtnRelease.setEnabled(False)
        self.ui.p2_ScrewBtnContract.setEnabled(False)
        self.ui.p2_ScrewBtnExtend.setEnabled(False)
        self.ui.p2_BtnReleaseAllClamps.setEnabled(False)
        self.ui.p2_LblTaskRunning.show()
        self.ui.p2_StopWgtBtn.setEnabled(True)

    def drive_callback(self, case):
        """Publish a drive command (case 8 or 9) to the Arduino.

        Sends "<case>,<cycles>,<speed>,<final_deg>". In "number of cycles"
        mode final_deg is 0. In "total insertion" mode the target distance is
        split into whole cycles plus a final partial-cycle rotation.
        """
        if case == 8:
            by_cycles = self.ui.p3_CyclesRadio.isChecked()
            speed = int(self.ui.p3_SpeedSldr.value())
            insertion_mm = float(self.ui.p3_InsertionSpinBox.value())
            cycle_count = int(self.ui.p3_CyclesSpinBox.value())
        else:
            by_cycles = self.ui.p4_CyclesRadio.isChecked()
            speed = int(self.ui.p4_SpeedSldr.value())
            insertion_mm = float(self.ui.p4_InsertionSpinBox.value())
            cycle_count = int(self.ui.p4_CyclesSpinBox.value())

        if by_cycles:
            cycles, final_deg = cycle_count, 0
        else:
            cycles, final_deg = self._split_insertion(insertion_mm)

        # Validate before sending
        if cycles == 0 and final_deg == 0:
            self.get_logger().warn("Drive command ignored: zero travel")
            return
        if speed == 0:
            self.get_logger().warn("Drive command ignored: speed = 0")
            return

        total_cycles = cycles + (1 if final_deg else 0)

        msg = String()
        msg.data = f"{case},{cycles},{speed},{final_deg}\n"
        self.gui_publisher.publish(msg)
        self.get_logger().info(f"Publishing: {msg.data.strip()}")

        # Lock UI while task runs
        self.ui.selectFunctionComboBox.setEnabled(False)

        if case == 8:
            self.ui.p3_CyclesRadio.setEnabled(False)
            self.ui.p3_InsertionRadio.setEnabled(False)
            self.ui.p3_CyclesSpinBox.setEnabled(False)
            self.ui.p3_InsertionSpinBox.setEnabled(False)
            self.ui.p3_SpeedSldr.setEnabled(False)
            self.ui.p3_BtnTaskRun.setEnabled(False)
            self.ui.p3_LblTaskRunningUpdate.setText(f"(0 of {total_cycles} cycles complete)")
            self.ui.p3_LblTaskRunning.show()
            self.ui.p3_LblTaskRunningUpdate.show()
            self.ui.p3_StopWgtBtn.setEnabled(True)

        elif case == 9:
            self.ui.p4_CyclesRadio.setEnabled(False)
            self.ui.p4_InsertionRadio.setEnabled(False)
            self.ui.p4_CyclesSpinBox.setEnabled(False)
            self.ui.p4_InsertionSpinBox.setEnabled(False)
            self.ui.p4_SpeedSldr.setEnabled(False)
            self.ui.p4_BtnTaskRun.setEnabled(False)
            self.ui.p4_LblTaskRunningUpdate.setText(f"(0 of {total_cycles} cycles complete)")
            self.ui.p4_LblTaskRunning.show()
            self.ui.p4_LblTaskRunningUpdate.show()
            self.ui.p4_StopWgtBtn.setEnabled(True)

    def stop_pub_callback(self):
        """Publish stop signal 'S' to interrupt any running task."""
        msg = String()
        msg.data = "S"
        self.gui_publisher.publish(msg)
        self.get_logger().info("Publishing: STOP")

        # Disable stop buttons immediately — full reset happens when
        # serial_node receives "false" from the Arduino
        self.ui.p2_StopWgtBtn.setEnabled(False)
        self.ui.p3_StopWgtBtn.setEnabled(False)
        self.ui.p4_StopWgtBtn.setEnabled(False)

    # ------------------------------------------------------------------
    # UI helpers
    # ------------------------------------------------------------------

    def _split_insertion(self, mm):
        """Split a target insertion distance (mm) into whole cycles plus a
        final partial-cycle screw rotation in whole degrees (0-719)."""
        per = self.needle_distance_per_cycle
        full = int(mm // per)
        remainder = mm - full * per
        final_deg = int(round(self.screw_degrees_per_cycle * remainder / per))
        if final_deg >= self.screw_degrees_per_cycle:   # rounded up to a whole turn
            full += 1
            final_deg = 0
        if final_deg < 1:
            final_deg = 0
        return full, final_deg

    def _insertion_breakdown(self, mm):
        """Human-readable '= N cycle(s) + D deg' summary for a mm target."""
        full, final_deg = self._split_insertion(mm)
        if final_deg:
            return f"= {full} cycle(s) + {final_deg}°"
        return f"= {full} cycle(s)"

    def _update_mode(self, *_):
        """Enable only the input matching each page's selected drive mode."""
        p3_by_cycles = self.ui.p3_CyclesRadio.isChecked()
        self.ui.p3_CyclesSpinBox.setEnabled(p3_by_cycles)
        self.ui.p3_InsertionSpinBox.setEnabled(not p3_by_cycles)

        p4_by_cycles = self.ui.p4_CyclesRadio.isChecked()
        self.ui.p4_CyclesSpinBox.setEnabled(p4_by_cycles)
        self.ui.p4_InsertionSpinBox.setEnabled(not p4_by_cycles)

    def _update_needle_distance(self, *_):
        """Refresh the mm / cycle readouts on both drive pages."""
        per = self.needle_distance_per_cycle
        p3_dist = int(self.ui.p3_CyclesSpinBox.value()) * per
        p4_dist = int(self.ui.p4_CyclesSpinBox.value()) * per
        self.ui.p3_CyclesLblDistance.setText(f"{p3_dist:.3f}")
        self.ui.p4_CyclesLblDistance.setText(f"{p4_dist:.3f}")
        self.ui.p3_InsertionLblBreakdown.setText(
            self._insertion_breakdown(float(self.ui.p3_InsertionSpinBox.value())))
        self.ui.p4_InsertionLblBreakdown.setText(
            self._insertion_breakdown(float(self.ui.p4_InsertionSpinBox.value())))

    def reset_ui(self):
        """
        Restore all UI elements to their idle state.
        Called by serial_node when the Arduino sends 'false'.
        """
        ui = self.ui
        ui.selectFunctionComboBox.setEnabled(True)

        # Page 2 Setup
        ui.p2_TopClampBtnTighten.setEnabled(True)
        ui.p2_TopClampBtnRelease.setEnabled(True)
        ui.p2_BotClampBtnTighten.setEnabled(True)
        ui.p2_BotClampBtnRelease.setEnabled(True)
        ui.p2_ScrewBtnContract.setEnabled(True)
        ui.p2_ScrewBtnExtend.setEnabled(True)
        ui.p2_BtnReleaseAllClamps.setEnabled(True)
        ui.p2_LblTaskRunning.hide()
        ui.p2_StopWgtBtn.setEnabled(False)

        # Page 3 Forward Drive
        ui.p3_CyclesRadio.setEnabled(True)
        ui.p3_InsertionRadio.setEnabled(True)
        ui.p3_SpeedSldr.setEnabled(True)
        ui.p3_BtnTaskRun.setEnabled(True)
        ui.p3_LblTaskRunning.hide()
        ui.p3_LblTaskRunningUpdate.hide()
        ui.p3_StopWgtBtn.setEnabled(False)

        # Page 4 Backward Drive
        ui.p4_CyclesRadio.setEnabled(True)
        ui.p4_InsertionRadio.setEnabled(True)
        ui.p4_SpeedSldr.setEnabled(True)
        ui.p4_BtnTaskRun.setEnabled(True)
        ui.p4_LblTaskRunning.hide()
        ui.p4_LblTaskRunningUpdate.hide()
        ui.p4_StopWgtBtn.setEnabled(False)

        # Restore the cycles/insertion spinbox enable state per selected mode
        self._update_mode()
