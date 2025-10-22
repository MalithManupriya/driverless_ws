from std_msgs.msg import Header
from geometry_msgs.msg import Point

class Cone:
    UNKNOWN = 0
    BLUE = 1
    YELLOW = 2
    
    def __init__(self):
        self.color = self.UNKNOWN
        self.confidence = 0.0
        self.position = Point()
        self.bbox = BoundingBox()

class BoundingBox:
    def __init__(self):
        self.x = 0
        self.y = 0
        self.width = 0
        self.height = 0

class ConeDetection:
    def __init__(self):
        self.header = Header()
        self.cones = []

class ConeDetections:
    def __init__(self):
        self.header = Header()
        self.cones = []

class ConeMap:
    def __init__(self):
        self.header = Header()
        self.cones = []

class Path:
    def __init__(self):
        self.header = Header()
        self.path = []