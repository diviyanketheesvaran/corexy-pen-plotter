# CoreXY Pen Plotter

A desktop CoreXY pen plotter built over winter break 2026 by **Diviyan Ketheesvaran** and **Kensen Wang**:
3D-printed frame and carriage (SolidWorks), GRBL 1.1 on an Arduino Uno + CNC Shield V3,
two NEMA 17 steppers on GT2 belts, and a servo pen lift.

## Software: `svg2gcode.py`

Turns any SVG drawing into G-code for the plotter.

1. **Parse** the SVG into strokes (transforms and units applied, curves cut into 0.1 mm pieces)
2. **Fit** the drawing onto the 230 × 230 mm paper (uniform scale, Y flipped, centred, 10 mm margin)
3. **Order** the strokes (greedy nearest neighbour, strokes may be reversed) and **merge** touching ones
4. **Write G-code** (pen up/down with a servo settle pause, bounds check, no program-end command)
5. **Save a preview** PNG (black = ink, red = pen-up travel)

### Setup

```
python -m venv .venv
.venv\Scripts\activate          (macOS/Linux: source .venv/bin/activate)
python -m pip install -r requirements.txt
```

### Use

```
python svg2gcode.py drawing.svg
python svg2gcode.py drawing.svg --pen-up "M3 S90" --pen-down "M3 S200" --feed 2500 --margin 15
python svg2gcode.py --help
```

Writes `drawing.gcode` and `drawing_preview.png`. Stream the G-code with Universal Gcode Sender.

**Before the first drawing**, home the machine (`$H`), jog the pen to the front-left corner of the paper,
and send `G10 L20 P1 X0 Y0`. The G-code draws in these paper coordinates.

Text must be converted to paths first (Inkscape: *Path > Object to Path*).

## Machine

- CoreXY, 80 steps/mm (200 steps × 1/16 microstepping ÷ 40 mm per pulley turn)
- Paper 230 × 230 mm, pen reach X ±139, Y −192 to +100 mm (machine frame)
- GRBL 1.1h servo fork, servo on D11, pen lift about 4 mm
