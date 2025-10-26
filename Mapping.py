import math
import random
from point import Point
import matplotlib.pyplot as plt

#הפונקציה מחשבת את המרחק האוקלידי בין שתי נקודות תלת-ממדיות p1 ו-p2.
def calculate_distance(p1, p2):
    return math.sqrt((p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2 + (p1.z - p2.z) ** 2)

#הפונקציה מחשבת נקודת ביניים על קו ישר בין start ל-target, תוך שמירה על מרחק מוגדר(step).
def solve_point(start, target, step):
    dist = calculate_distance(start, target)
    if 1.5 <= dist <= step:
        return target
    if dist == 0:
        return start  # אם כבר הגענו ליעד
    new_x = start.x + (target.x - start.x) * step / dist
    new_y = start.y + (target.y - start.y) * step / dist
    new_z = start.z + (target.z - start.z) * step / dist
    return Point(new_x, new_y, new_z)

#הפונקציה בונה מסלול ניווט בין נקודות A, B, C, D ומוודאת שהרובוט נע בצעדים קטנים של 3 ק"מ. היא מחלקת את הדרך לנקודות ביניים ומוודאת הגעה לנקודות יעד C ו- D.
def generate_final_navigation_path(A, B, C, D, step=3, min_dist=1.5):
    path, last_BC, last_AD = [A, B], B, A
    def advance_point(current, target):
        d = calculate_distance(current, target)
        return target if min_dist <= d <= step else solve_point(current, target, step)

    last_BC = advance_point(last_BC, C)
    path.append(last_BC)
    while True:
        for current, target in [(last_BC, C), (last_AD, D)]:
            if calculate_distance(current, target) <= min_dist and target not in path:
                path.append(target)
        if C in path and D in path:
            break
        for _ in range(2):
            last_AD = advance_point(last_AD, D)
            if last_AD not in path: path.append(last_AD)
        for _ in range(2):
            last_BC = advance_point(last_BC, C)
            if last_BC not in path: path.append(last_BC)
    return path

#הפונקציה מחשבת נקודה חדשה במסלול התת-ימי, תוך ירידה בעומק עם סטיית זרם קלה, במצב של ים רגוע.
def calculate_new_depth(path):
    ran=random.uniform(-0.3, 0.3)
    return Point(path[-1].x +ran, path[-1].y + ran, path[-1].z - 3 + ran)

#הפונקציה יוצרת קומה שניה של נקודות במסלול תלת-ממדי, על בסיס המסלול הקיים, כדי ליצור נתיב דו-שכבתי עבור הרובוט התת-ימי שלי.
def build_second_layer(path):
    adjusted_layer = [Point(p.x, p.y, path[-1].z) for p in list(reversed(path[:-1]))]
    return path + adjusted_layer

def plot_3d_layers(floor1, floor2):
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    for layer, color, label in [(floor1, 'turquoise', 'קומה ראשונה'), (floor2, 'lightblue', 'קומה שנייה')]:
        x, y, z = zip(*layer)
        ax.plot(x, y, z, color=color, label=label)
        ax.scatter(x, y, z, color=color)
    ax.set(xlabel='X', ylabel='Y', zlabel='Z', title='מסלול ניווט תלת-ממדי')
    ax.legend()
    plt.show()