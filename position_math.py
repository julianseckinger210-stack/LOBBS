FIELD_WIDTH_MM = 2000
FIELD_HEIGHT_MM = 1000
OFFSET_FRONT_MM = 85
OFFSET_RIGHT_MM = 132
OFFSET_BACK_MM = 82
OFFSET_LEFT_MM = 132


def calculate_position(distance_front, distance_right, distance_back, distance_left):
    corrected_front = distance_front + OFFSET_FRONT_MM
    corrected_right = distance_right + OFFSET_RIGHT_MM
    corrected_back = distance_back + OFFSET_BACK_MM
    corrected_left = distance_left + OFFSET_LEFT_MM

    x = (corrected_left + FIELD_WIDTH_MM - corrected_right) / 2
    y = (corrected_back + FIELD_HEIGHT_MM - corrected_front) / 2
    return x, y
