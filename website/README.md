# Team website

Everything about the robot code: every class, the autos, TeleOp, aim points, routes, the math, our experiments, and a physics and math course.

Open `site/index.html` in a browser. It works without a server. The fonts come from Google Fonts, so without internet the text looks plainer.

## Updating it after a code change

1. Build the app, then run `source/javadoc.sh <empty folder>`. It writes the Javadoc into `site/javadoc/`, which the page "Javadoc" shows. It needs JDK 17.
2. `node source/build.mjs` writes the pages into `site/`. It needs Node 22 or newer. It reads the methods, settings, all shooter settings (`ShooterConfig`) and line counts from the Java code, and prints which Java files changed since the last build.
3. Texts are written by hand. Correct what the change made wrong:
   - `source/classes.mjs`: what each class does. The build stops if a class is missing here. A new package needs a line in `GROUPS`.
   - `source/build.mjs`: autos, TeleOp, field and math pages
   - `source/robust.mjs`: smart troubleshooting and the debug routine. The Java code in it is copied from the source files, and the build stops if a method is renamed
   - `source/lab.mjs`, `source/learn.mjs`: introduction, experiments, course
   - `source/plain.mjs`, `source/hype.mjs`: "In plain words" boxes, front page
   - `source/static/`: styles, calculators and charts. The calculators repeat formulas from the Java code.
4. If a path, pose or setting of an auto changed: build the app, then `source/routes.sh <empty folder>`, then step 2 again.
5. If the workflow in a diagram changed: edit `source/diagrams/<name>.json`, then `node source/diagrams.mjs <Archify folder> <empty folder> <name>`. The source lines in these files must be right too. [Archify](https://github.com/tt-a1i/archify) is not in this repository.
6. `node source/check.mjs <empty folder>` opens every page in Chrome, at desktop and phone size. It prints errors, broken links and overflow, and saves pictures.

`source/data/lab.json` holds the recorded shots, spin-ups and battery readings that the charts show.

The page "Engineering portfolio" shows `source/static/portfolio-*.png` and offers `portfolio.pdf`. These are copies from the team's Portfolio folder, which is not in this repository. Replace them when the portfolio changes. The published site does not serve Word files to the public, so the Word version is only in that folder.
