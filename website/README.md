# Team website

Everything about the robot code: every class, the autos, TeleOp, aim points, routes, the math, our experiments, and a physics and math course.

Open `site/index.html` in a browser. It works without a server. The fonts come from Google Fonts, so without internet the text looks plainer.

## Updating it after a code change

1. `node source/build.mjs` writes the pages into `site/`. It needs Node 22 or newer. It reads the methods, settings, shooting velocities and line counts from the Java code, and prints which Java files changed since the last build.
2. Texts are written by hand. Correct what the change made wrong:
   - `source/classes.mjs`: what each class does. The build stops if a class is missing here.
   - `source/build.mjs`: autos, TeleOp, field and math pages
   - `source/lab.mjs`, `source/learn.mjs`: introduction, experiments, course
   - `source/plain.mjs`, `source/hype.mjs`: "In plain words" boxes, front page
   - `source/static/`: styles, calculators and charts. The calculators repeat formulas from the Java code.
3. If a path, pose or setting of an auto changed: build the app, then `source/routes.sh <empty folder>`, then step 1 again.
4. If the workflow in a diagram changed: edit `source/diagrams/<name>.json`, then `node source/diagrams.mjs <Archify folder> <empty folder> <name>`. The source lines in these files must be right too. [Archify](https://github.com/tt-a1i/archify) is not in this repository.
5. `node source/check.mjs <empty folder>` opens every page in Chrome, at desktop and phone size. It prints errors, broken links and overflow, and saves pictures.

`source/data/lab.json` holds the recorded shots, spin-ups and battery readings that the charts show.
