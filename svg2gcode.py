"""
svg2gcode.py - turn an SVG drawing into G-code for our CoreXY pen plotter
(GRBL firmware, servo pen lift on the spindle output).

Pieces:
  1. load_polylines   SVG file   -> strokes (each stroke = the points the pen visits without lifting)
  2. fit_to_paper     SVG units  -> millimetres on the paper (scaled, flipped, centred)
  3. order_strokes    reorder the strokes so the pen travels less between them
     merge_strokes    join strokes that touch so the pen lifts less
  4. to_gcode         strokes    -> G-code text for GRBL
  5. save_preview     strokes    -> PNG picture of exactly what will be drawn

  python svg2gcode.py test.svg --feed 2000 -o check.gcode
"""

import argparse
import math
import os

import numpy as np
from svgelements import SVG, Path, Shape, Move, Line, Close


# settings

PAPER_W = 230.0          # paper width, mm
PAPER_H = 230.0          # paper height, mm
MARGIN = 10.0            # blank border kept on every side, mm
TOL_MM = 0.1             # longest straight piece used to draw a curve, mm

PEN_UP = "M3 S90"        # servo command that lifts the pen   (set UNO vals at meetup)
PEN_DOWN = "M3 S200"     # servo command that lowers the pen  (set UNO vals at meetup)
PEN_DWELL = 0.15         # seconds to wait after moving the pen (GRBL doesn't wait for the servo)
DRAW_F = 3000            # drawing speed, mm/min
TRAVEL_F = 6000          # pen-up travel speed ($110), mm/min - only used for the time estimate

FLIP_Y = np.array([1.0, -1.0])     # multiply a point by this to flip its Y


# wrappers/helpers

def first_point(stroke):
    return stroke[0]

def last_point(stroke):
    return stroke[len(stroke) - 1]

def distance(a, b):
    return float(np.linalg.norm(a - b))

def x_and_y(points):
    """Split strokes into a list of X, Y values (for plotting)."""
    xs = []
    ys = []
    for point in points:
        xs.append(point[0])
        ys.append(point[1])
    return xs, ys

def num(value):
    """Number -> short text for G-code, rounded to 0.001 mm."""
    return str(round(float(value), 3))

# 1. SVG -> strokes

def load_polylines(svg_file, tol):
    """Read an SVG and return a list of strokes in SVG units.
    Each stroke is an (N, 2) array of points the pen visits without lifting.
    Curves are cut into straight pieces no longer than `tol` (SVG units)."""
    svg = SVG.parse(svg_file)            # applies every transform and unit conversion for us
    strokes = []

    for element in svg.elements():
        if not isinstance(element, Shape):             # groups, text, images - nothing to draw
            continue
        if element.values.get("display") == "none":    # hidden in the SVG - don't draw it
            continue
        if element.values.get("visibility") == "hidden":
            continue

        current = []                                   # points of the stroke being built
        for segment in Path(element):                  # rect/circle/polygon -> path segments
            if isinstance(segment, Move):
                # pen-up jump: finish the stroke we were building, start a new one
                if len(current) > 1:
                    strokes.append(np.array(current))
                current = [(segment.end.x, segment.end.y)]

            elif isinstance(segment, (Line, Close)):
                # straight line - only the end point is new
                if segment.end is not None:
                    current.append((segment.end.x, segment.end.y))

            else:
                # curve (Bezier or arc): sample it in equal steps of t from 0 to 1
                pieces = max(2, math.ceil(segment.length() / tol))
                for i in range(1, pieces + 1):
                    point = segment.point(i / pieces)
                    current.append((point.x, point.y))

        if len(current) > 1:
            strokes.append(np.array(current))

    return strokes


# 2. fit onto the paper

def bounding_box(strokes):
    """Lowest (x, y) and highest (x, y) over every point of every stroke."""
    points = np.vstack(strokes)
    return points.min(axis=0), points.max(axis=0)


def fit_to_paper(strokes, margin):
    """Scale, flip and centre the strokes so they fill the paper inside the margin.
    Returns (strokes in mm, scale in mm per SVG unit)."""
    low, high = bounding_box(strokes)
    size = np.maximum(high - low, 1e-9)                # avoid dividing by zero for a flat drawing

    usable_w = PAPER_W - 2 * margin
    usable_h = PAPER_H - 2 * margin
    scale = min(usable_w / size[0], usable_h / size[1])    # one scale for both axes = no stretching

    drawing_centre = (low + high) / 2
    paper_centre = np.array([PAPER_W / 2, PAPER_H / 2])

    fitted = []
    for stroke in strokes:
        points = (stroke - drawing_centre) * scale     # centre on (0, 0) and convert to mm
        points = points * FLIP_Y                       # SVG Y points down, the machine's Y points up
        points = points + paper_centre                 # move onto the middle of the paper
        fitted.append(points)
    return fitted, float(scale)


def load_for_paper(svg_file, margin):
    """Read the SVG twice: a rough pass to learn the scale, then a fine pass with
    curves cut into TOL_MM pieces on the paper."""
    rough = load_polylines(svg_file, tol=2.0)
    if len(rough) == 0:
        raise SystemExit("No drawable shapes found (in Inkscape use Path > Object to Path)")

    rough_result = fit_to_paper(rough, margin)
    scale = rough_result[1]

    fine = load_polylines(svg_file, tol=TOL_MM / scale)   # TOL_MM on paper, in SVG units
    return fit_to_paper(fine, margin)


# 3. order and merge

def travel_length(strokes):
    """Total pen-up distance (mm) to draw the strokes in this order, starting at (0, 0)."""
    position = np.array([0.0, 0.0])
    total = 0.0
    for stroke in strokes:
        total += distance(first_point(stroke), position)
        position = last_point(stroke)
    return total


def order_strokes(strokes):
    """Always draw the closest remaining stroke next.
    A stroke may be drawn backwards if its far end is the closer one."""
    starts = []
    ends = []
    for stroke in strokes:
        starts.append(first_point(stroke))
        ends.append(last_point(stroke))
    starts = np.array(starts)
    ends = np.array(ends)

    used = np.zeros(len(strokes), dtype=bool)
    position = np.array([0.0, 0.0])
    ordered = []

    for _ in range(len(strokes)):
        to_start = np.linalg.norm(starts - position, axis=1)    # distance to every stroke's start
        to_end = np.linalg.norm(ends - position, axis=1)        # ... and to every stroke's end
        to_start[used] = np.inf                                 # ignore strokes already drawn
        to_end[used] = np.inf

        best_start = int(np.argmin(to_start))
        best_end = int(np.argmin(to_end))

        if to_start[best_start] <= to_end[best_end]:
            chosen = best_start
            stroke = strokes[chosen]
        else:
            chosen = best_end
            stroke = np.flip(strokes[chosen], axis=0)           # draw it backwards

        used[chosen] = True
        ordered.append(stroke)
        position = last_point(stroke)

    return ordered


def merge_strokes(strokes, gap=0.05):
    """Join a stroke onto the previous one when it starts where that one ended."""
    merged = [strokes[0]]
    for i in range(1, len(strokes)):
        stroke = strokes[i]
        previous = merged[len(merged) - 1]
        if distance(first_point(stroke), last_point(previous)) <= gap:
            without_first = np.delete(stroke, 0, axis=0)        # its first point is already drawn
            merged[len(merged) - 1] = np.vstack([previous, without_first])
        else:
            merged.append(stroke)
    return merged


# 4. G-code

def check_bounds(strokes):
    """Refuse to continue if any point is off the paper."""
    low, high = bounding_box(strokes)
    slack = 1e-6
    inside = (low[0] >= -slack and low[1] >= -slack
              and high[0] <= PAPER_W + slack and high[1] <= PAPER_H + slack)
    if not inside:
        raise SystemExit("Drawing goes off the paper: X " + num(low[0]) + " to " + num(high[0])
                         + ", Y " + num(low[1]) + " to " + num(high[1]))


def draw_length(strokes):
    """Total pen-down distance (mm)."""
    total = 0.0
    for stroke in strokes:
        steps = np.diff(stroke, axis=0)                        # vector from each point to the next
        total += float(np.linalg.norm(steps, axis=1).sum())
    return total


def estimate_minutes(strokes, feed, dwell):
    seconds = draw_length(strokes) / feed * 60
    seconds = seconds + travel_length(strokes) / TRAVEL_F * 60
    seconds = seconds + len(strokes) * 2 * dwell              # one pen-down and one pen-up wait per stroke
    return seconds / 60


def to_gcode(strokes, pen_up, pen_down, dwell, feed):
    """Every stroke becomes: travel to its start, pen down, wait, draw through its points, pen up, wait."""
    wait = "G4 P" + str(dwell)
    lines = [
        "; pen plotter G-code from svg2gcode.py",
        "G21 ; millimetres",
        "G90 ; absolute coordinates",
        "G54 ; work coordinates: (0,0) = front-left corner of the paper",
        pen_up,
        wait,
    ]

    for stroke in strokes:
        start = first_point(stroke)
        lines.append("G0 X" + num(start[0]) + " Y" + num(start[1]))
        lines.append(pen_down)
        lines.append(wait)
        for i in range(1, len(stroke)):
            point = stroke[i]
            line = "G1 X" + num(point[0]) + " Y" + num(point[1])
            if i == 1:
                line = line + " F" + num(feed)                 # F is remembered, so set it once per stroke
            lines.append(line)
        lines.append(pen_up)
        lines.append(wait)

    lines.append("G0 X0 Y" + num(PAPER_H) + " ; park at the back so the drawing is visible")
    lines.append("; no M2/M30 on purpose: ending the program turns the spindle off (S0),"
                 " which would swing the servo to its far end")
    return "\n".join(lines) + "\n"


# 5. preview picture

def save_preview(strokes, png_path, margin, title):
    """Black = ink, red dotted = pen-up travel."""
    import matplotlib
    matplotlib.use("Agg")                     # draw straight to a file w/o window
    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(figsize=(6, 6))
    paper = plt.Rectangle((0, 0), PAPER_W, PAPER_H, fill=False, edgecolor="black")
    border = plt.Rectangle((margin, margin), PAPER_W - 2 * margin, PAPER_H - 2 * margin,
                           fill=False, edgecolor="0.75", linestyle="dashed")
    axes.add_patch(paper)
    axes.add_patch(border)

    position = np.array([0.0, 0.0])
    for stroke in strokes:
        start = first_point(stroke)
        axes.plot([position[0], start[0]], [position[1], start[1]],
                  linestyle="dotted", color="tab:red", linewidth=0.5)
        xs, ys = x_and_y(stroke)
        axes.plot(xs, ys, color="black", linewidth=0.7)
        position = last_point(stroke)

    axes.set_aspect("equal")
    axes.set_xlim(-5, PAPER_W + 5)
    axes.set_ylim(-5, PAPER_H + 5)
    axes.set_xlabel("X (mm)")
    axes.set_ylabel("Y (mm)")
    axes.set_title(title, fontsize=9)
    figure.savefig(png_path, dpi=150, bbox_inches="tight")
    plt.close(figure)


# cl

def read_arguments():
    parser = argparse.ArgumentParser(description="SVG to pen plotter G-code (GRBL, CoreXY, servo pen)")
    parser.add_argument("svg", nargs="?", default="test.svg", help="input SVG file")
    parser.add_argument("-o", "--out", help="output .gcode file (default: next to the SVG)")
    parser.add_argument("--margin", type=float, default=MARGIN, help="blank border in mm")
    parser.add_argument("--pen-up", default=PEN_UP, help='servo command to lift the pen, e.g. "M3 S90"')
    parser.add_argument("--pen-down", default=PEN_DOWN, help='servo command to lower the pen, e.g. "M3 S200"')
    parser.add_argument("--dwell", type=float, default=PEN_DWELL, help="seconds to wait after each pen move")
    parser.add_argument("--feed", type=float, default=DRAW_F, help="drawing speed in mm/min")
    parser.add_argument("--no-optimize", action="store_true", help="keep the SVG's stroke order")
    return parser.parse_args()


def main():
    args = read_arguments()

    strokes, scale = load_for_paper(args.svg, args.margin)
    travel_before = travel_length(strokes)
    if not args.no_optimize:
        strokes = order_strokes(strokes)
        strokes = merge_strokes(strokes)
    check_bounds(strokes)

    minutes = estimate_minutes(strokes, args.feed, args.dwell)
    summary = (str(len(strokes)) + " strokes"
               + " | draw " + str(round(draw_length(strokes))) + " mm"
               + " | travel " + str(round(travel_before)) + " -> " + str(round(travel_length(strokes))) + " mm"
               + " | about " + str(round(minutes, 1)) + " min")

    if args.out:
        gcode_path = args.out
    else:
        gcode_path = os.path.splitext(args.svg)[0] + ".gcode"
    preview_path = os.path.splitext(gcode_path)[0] + "_preview.png"

    with open(gcode_path, "w") as file:
        file.write(to_gcode(strokes, args.pen_up, args.pen_down, args.dwell, args.feed))
    save_preview(strokes, preview_path, args.margin, os.path.basename(args.svg) + "  |  " + summary)

    print(summary)
    print("wrote " + gcode_path)
    print("wrote " + preview_path)


if __name__ == "__main__":
    main()