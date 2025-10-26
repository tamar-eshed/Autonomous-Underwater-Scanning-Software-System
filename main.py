import math, time
from Mapping import generate_final_navigation_path, calculate_new_depth, build_second_layer, calculate_distance
from Navigation import calculate_steering_correction, calculate_next_position, main_sonar, calculate_mine_position, identify_object
from point import Point, Vertex
from Navigation_Simulation import plot_graph_3d_matplotlib_only, update_robot_position_on_plot, finalize_plot, plot_sonar_beams

def main():
    points = []
    print("--- הגדרת נקודות מיפוי ---")
    for i in range(4):
        x, y, z = float(input(f"הזן x עבור נקודה {i + 1}: ")), float(input(f"הזן y עבור נקודה {i + 1}: ")), float(input(f"הזן z (שלילי לעומק) עבור נקודה {i + 1}: "))
        while z > 0: z = float(input("עומק (z) חייב להיות שלילי. נסה שוב: "))
        points.append(Point(x, y, z))

    print("\n--- בניית מסלול ---")
    path_first_floor = generate_final_navigation_path(*points)
    new_depth_point_obj = calculate_new_depth(path_first_floor)
    final_path = build_second_layer(path_first_floor + [new_depth_point_obj])
    print("נתיב סופי עם שכבה שנייה:"); [print(p) for p in final_path]

    print("\n--- בניית הגרף ---")
    graph = [Vertex(p) for p in final_path]
    for i in range(len(graph) - 1):
        graph[i].add_edge(graph[i + 1]); graph[i + 1].add_edge(graph[i]); graph[i].set_ptr1(graph[i + 1])
    if graph: graph[-1].set_ptr1(None)

    idx_new_depth_point = -1
    for k, v in enumerate(graph):
        if v.get_point() == new_depth_point_obj: idx_new_depth_point = k; break

    if idx_new_depth_point != -1 and idx_new_depth_point - 1 >= 0 and idx_new_depth_point + 1 < len(graph):
        graph[idx_new_depth_point - 1].set_ptr1(graph[idx_new_depth_point + 1])

    Z_TOLERANCE = 0.1
    for i in range(len(graph)):
        if i + 3 < len(graph):
            can_form_ptr2 = False
            if abs(graph[i].get_point().z - graph[i + 3].get_point().z) > Z_TOLERANCE: continue
            if idx_new_depth_point == -1 or i < idx_new_depth_point:
                if i % 2 == 0: can_form_ptr2 = True
            elif i > idx_new_depth_point:
                if (i - (idx_new_depth_point + 1)) >= 0 and (i - (idx_new_depth_point + 1)) % 2 == 0: can_form_ptr2 = True
            if can_form_ptr2: graph[i].set_ptr2(graph[i + 3]); graph[i + 3].set_ptr2(graph[i])

    print("\n מבנה הגרף שנבנה:")
    for i, v in enumerate(graph):
        n_str = ', '.join([f"({n.get_point().x:.1f},{n.get_point().y:.1f},{n.get_point().z:.1f})" for n in v.get_neighbors()])
        ptr1_str = f"({v.get_ptr1().get_point().x:.1f},{v.get_ptr1().get_point().y:.1f},{v.get_ptr1().get_point().z:.1f})" if v.get_ptr1() else "ללא"
        ptr2_str = f"({v.get_ptr2().get_point().x:.1f},{v.get_ptr2().get_point().y:.1f},{v.get_ptr2().get_point().z:.1f})" if v.get_ptr2() else "ללא"
        print(f"קודקוד {i} @ {v.get_point()}: שכנים: {n_str}, ptr1 מחובר אל: {ptr1_str}, ptr2 מחובר אל: {ptr2_str}")
    plot_graph_3d_matplotlib_only(graph)

    print("\n--- מתחיל ניווט ---")
    current_heading, i = 0.0, 0
    robot_path_history, all_detected_mines = [], []
    current_point = graph[0].get_point()
    robot_path_history.append(current_point); update_robot_position_on_plot(current_point, robot_path_history)

    mine_triggered_and_avoiding = False
    mine_detection_segment_start_idx, mine_detection_segment_end_idx = 0, 1
    mine_trigger_distance_ratio, mine_simulated_distance, mine_simulated_amplitude = 0.5, 1.0, -10.0
    vertex_to_retreat_to, retreating_from_mine, traversing_ptr2 = None, False, False

    while i < len(graph):
        current_vertex = graph[i]
        print(f"\n הרובוט נמצא בקודקוד {i} @ {current_point}")

        if i == len(graph) - 1 and not traversing_ptr2: print(" הרובוט הגיע לנקודה הסופית! סיום מסלול!!!"); break

        target_vertex = None
        if retreating_from_mine:
            target_vertex = vertex_to_retreat_to
            if not target_vertex: print(f" שגיאה: לא הוגדר יעד נסיגה. עוצר ניווט."); break
            print(f" נסוג מקודקוד {i} ({current_point}) לעבר {target_vertex.get_point()}.")
        elif traversing_ptr2:
            target_vertex = current_vertex.get_ptr2()
            if not target_vertex: print(f" שגיאה: קודקוד {i} אין לו ptr2 זמין לסטיית מוקש. עוצר ניווט."); break
            print(f" מתקדם מקודקוד {i} ({current_point}) לעבר {target_vertex.get_point()} דרך ptr2 (סטיית מוקש).")
        else:
            target_vertex = current_vertex.get_ptr1()
            if not target_vertex: print(f" שגיאה: קודקוד {i} אין לו ptr1 זמין. עוצר ניווט."); break
            print(f" מתקדם מקודקוד {i} ({current_point}) לעבר {target_vertex.get_point()} דרך ptr1.")

        target_point = target_vertex.get_point()
        target_index = next((j for j, v in enumerate(graph) if v.get_point() == target_point), -1)

        if target_index == -1: print(f" שגיאה פנימית: נקודת היעד {target_point} לא נמצאה בגרף. עוצר ניווט."); break

        angle_needed = calculate_steering_correction(current_point, target_point, current_heading)
        current_heading = (current_heading + angle_needed) % 360
        print(f" זווית היגוי נדרשת: {angle_needed:.2f}°, כיוון נוכחי: {current_heading:.2f}°")

        step_distance = 1.0
        max_steps = int(math.ceil(calculate_distance(current_point, target_point) / step_distance)) + 50
        steps_taken = 0

        while True:
            if not mine_triggered_and_avoiding and not retreating_from_mine and not traversing_ptr2:
                if i == mine_detection_segment_start_idx and target_index == mine_detection_segment_end_idx:
                    total_segment_distance = calculate_distance(graph[mine_detection_segment_start_idx].get_point(), graph[mine_detection_segment_end_idx].get_point())
                    traversed_distance = calculate_distance(graph[mine_detection_segment_start_idx].get_point(), current_point)

                    if traversed_distance / total_segment_distance >= mine_trigger_distance_ratio:
                        print("\n*** סימולציה: מוקש זוהה בקדמת הרובוט על קשת ptr1! ***"); mine_triggered_and_avoiding = True; retreating_from_mine = True
                        simulated_mine_sonar_result = {"direction": "קדימה", "distance_m": mine_simulated_distance, "amplitude_db": mine_simulated_amplitude, "identity": identify_object(mine_simulated_amplitude), "horizontal_angle_offset_deg": 0, "vertical_angle_offset_deg": 0}
                        sonar_results_display = [simulated_mine_sonar_result]
                        print("\n--- נתוני סונאר נוכחיים (מוקש) ---"); [print(f"כיוון: {r['direction']}\n  מרחק: {r['distance_m']} מ׳\n  עוצמה: {r['amplitude_db']} dB\n  זיהוי: {r['identity']}") for r in sonar_results_display]
                        plot_sonar_beams(current_point, current_heading, sonar_results_display)

                        mine_pos = calculate_mine_position(current_point, simulated_mine_sonar_result['distance_m'], current_heading, simulated_mine_sonar_result['horizontal_angle_offset_deg'], simulated_mine_sonar_result['vertical_angle_offset_deg'])
                        if all(calculate_distance(mine_pos, em) >= 0.5 for em in all_detected_mines):
                            all_detected_mines.append(mine_pos); print(f" **אזהרה: מוקש זוהה במיקום: {mine_pos}**")

                        print("\n*** מבצע הימנעות ממוקש: סיבוב 360° ***")
                        for _ in range(360): current_heading = (current_heading + 1) % 360; time.sleep(0.005)
                        print(f" השלם סיבוב 360°. כיוון נוכחי: {current_heading:.2f}°")
                        vertex_to_retreat_to = graph[mine_detection_segment_start_idx]; break

            if not retreating_from_mine and not traversing_ptr2:
                sonar_results = main_sonar()
                print("\n--- נתוני סונאר נוכחיים ---"); [print(f"כיוון: {r['direction']}\n  מרחק: {r['distance_m']} מ׳\n  עוצמה: {r['amplitude_db']} dB\n  זיהוי: {r['identity']}") for r in sonar_results]
                plot_sonar_beams(current_point, current_heading, sonar_results)
                for res in sonar_results:
                    if res['identity'] == " פצצה":
                        mine_pos = calculate_mine_position(current_point, res['distance_m'], current_heading, res['horizontal_angle_offset_deg'], res['vertical_angle_offset_deg'])
                        if all(calculate_distance(mine_pos, em) >= 0.5 for em in all_detected_mines):
                            all_detected_mines.append(mine_pos); print(f" **אזהרה: מוקש זוהה במיקום: {mine_pos}**")

            current_point = calculate_next_position(current_point, target_point, current_heading, step_distance)
            robot_path_history.append(current_point); update_robot_position_on_plot(current_point, robot_path_history)
            time.sleep(1.0)

            dist_to_target = calculate_distance(current_point, target_point)
            if dist_to_target < 0.3:
                print(f" הרובוט הגיע לנקודה {target_index} ({target_point})")
                current_point = target_point; robot_path_history.append(current_point); update_robot_position_on_plot(current_point, robot_path_history)
                if retreating_from_mine:
                    print(f" **הרובוט נסוג בהצלחה לנקודה ההתחלתית ({target_point}).**")
                    retreating_from_mine = False
                    if current_vertex.get_ptr2(): traversing_ptr2 = True; i = target_index
                    else: print(f" שגיאה: אין קשת ptr2 זמינה מנקודה {target_point} לאחר נסיגה. עוצר ניווט."); return
                elif traversing_ptr2:
                    print(f" **הרובוט סיים את מעבר ה-ptr2 בנקודה {target_point}.**")
                    traversing_ptr2 = False; mine_triggered_and_avoiding = False; i = target_index
                else: i = target_index
                break

            steps_taken += 1
            if steps_taken > max_steps:
                print(f" עברתי יותר מדי צעדים בניסיון להגיע לנקודה {target_index}. עוצר ניווט.")
                if dist_to_target < 1.0:
                    print(f" הרובוט קרוב יחסית ליעד ({dist_to_target:.2f} מטר). מקדמים אותו ליעד וממשיכים.")
                    current_point = target_point; robot_path_history.append(current_point); update_robot_position_on_plot(current_point, robot_path_history)
                    if retreating_from_mine:
                        print(f" **הרובוט נסוג בהצלחה לנקודה ההתחלתית ({target_point}).**")
                        retreating_from_mine = False
                        if current_vertex.get_ptr2(): traversing_ptr2 = True; i = target_index
                        else: print(f" שגיאה: אין קשת ptr2 זמינה מנקודה {target_point} לאחר נסיגה. עוצר ניווט."); return
                    elif traversing_ptr2:
                        print(f" **הרובוט סיים את מעבר ה-ptr2 בנקודה {target_point}.**")
                        traversing_ptr2 = False; mine_triggered_and_avoiding = False; i = target_index
                    else: i = target_index
                    break
                else: print(f" הרובוט רחוק מדי מהיעד ({dist_to_target:.2f} מטר). עוצר ניווט לחלוטין."); return

    finalize_plot(); print("\n--- סימולציית ניווט הסתיימה ---")
    print("\n--- סיכום מוקשים שזוהו לאורך המסלול ---")
    if all_detected_mines: [print(f"מוקש {idx + 1}: {m}") for idx, m in enumerate(all_detected_mines)]
    else: print("--- לא זוהו מוקשים לאורך המסלול ---")

if __name__ == "__main__":
    main()
#דוגמא להרצה
# נקודה 1:
# (10,5,−10)
# נקודה 2:
# (18,5,−10)
# נקודה 3:
# (18,13,−10)
# נקודה 4:
# (10,13,−10)




