class Point:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z

    def get_x(self):
        return self.x

    def get_y(self):
        return self.y

    def get_z(self):
        return self.z

    def set_x(self, x):
        self.x = x

    def set_y(self, y):
        self.y = y

    def set_z(self, z):
        self.z = z

    def __repr__(self):
        return f"({self.x}, {self.y}, {self.z})"


class Vertex:
    def __init__(self, p=None):
        self.p = p                    # מיקום מסוג Point
        self.edges = []               # רשימת קודקודים מקושרים
        self.prev = None
        self.ptr1 = None              # חץ 1
        self.ptr2 = None              # חץ 2

    def add_edge(self, vertex):
        if vertex not in self.edges:
            self.edges.append(vertex)

    def get_neighbors(self):
        return self.edges

    def set_prev(self, prev_vertex):
        self.prev = prev_vertex

    def get_prev(self):
        return self.prev

    def get_point(self):
        return self.p

    def set_ptr1(self, vertex):
        self.ptr1 = vertex

    def get_ptr1(self):
        return self.ptr1

    def set_ptr2(self, vertex):
        self.ptr2 = vertex

    def get_ptr2(self):
        return self.ptr2
