# =============================================================================
# ORIGIN: NEW
#   One place for the facts about the hand that several nodes need
#   (hand_driver_node, tactile_sim_node and hand_ui all import this file).
#   DIGITS follows the old project (andersbloch09/RoboticHand), see
#   the marked block. GRASP_MODES mirrors our own grasp_control_node.py.
# =============================================================================
"""Shared description of the hand: motor names, finger order and grasp modes."""

# >>> FROM OLD PROJECT: motion_editor_gui.py, KeyframeEditor.init_ui (digit_names)
# The 7 motors, in the same order as the old motion editor sliders.
# This is also the order of the [7] arrays on /hand/preshape and
# /hand/joint_states.
DIGITS = [
    "finger_0",         # Index flexion
    "finger_1",         # Middle flexion
    "finger_2",         # Ring flexion
    "finger_3",         # Pinky flexion
    "thumb_flexion",
    "thumb_abduction",  # Position only, no force sensor
    "index_abduction",  # Position only, no force sensor
]
# <<< END FROM OLD PROJECT

# Order of every [5] array on the /tactile/* topics (same as TH_tactile_control).
FINGER_NAMES = ["Thumb", "Index", "Middle", "Ring", "Pinky"]

# Which motor each entry of the /tactile/* arrays drives.
TACTILE_DIGITS = ["thumb_flexion", "finger_0", "finger_1", "finger_2", "finger_3"]

# Same structure and values as grasp_modes in
# TH_tactile_control/grasp_control_node.py. If a mode is added or changed
# there, change it here too (this is now the only other place).
GRASP_MODES = {
    1: {"name": "Cable Pinch", "active_fingers": [0, 1]},
    2: {"name": "Palm Grasp", "active_fingers": [0, 1, 2, 3, 4]},
    3: {"name": "Fingertip Grasp", "active_fingers": [0, 1, 2, 3, 4]},
}
