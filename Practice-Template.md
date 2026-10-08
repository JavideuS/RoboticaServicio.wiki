# P<number> · <Title>

> Copy this page, rename it `P<number>-<Title>` and replace everything in angle brackets. Delete this note and the "Adding a practice" section at the end.

| | |
|---|---|
| **Exercise** | [<name>](<link to the exercise statement>) |
| **Topics** | <three or four keywords> |
| **Code** | [`p<number>/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p<number>) |
| **Status** | Draft / Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]] · <other practices or reference articles>

## Contents

1. [Goal](#1-goal)
2. [Approach](#2-approach)
3. [Implementation](#3-implementation)
4. [Problems found](#4-problems-found)
5. [Results](#5-results)
6. [Limitations and future work](#6-limitations-and-future-work)

---

## 1. Goal

<What the exercise asks for, in two or three sentences.>

## 2. Approach

<The idea in plain words, and the pipeline if there are several stages. A small diagram or table of files helps.>

## 3. Implementation

<One subsection per stage. For each: what it does, why it was done this way, and the parameters that matter.>

## 4. Problems found

<Symptom → what was measured → cause → fix. Keep the attempts that did not work.>

## 5. Results

<Numbers and how they were measured. Before/after tables and images. Video of a full run.>

## 6. Limitations and future work

<What is still wrong or missing.>

---

## Adding a practice

1. Copy this page as `P<number>-<Title>.md` and fill it in.
2. Put its images in `images/p<number>/`.
3. Make a cover (480 × 640) with the script in `tools/`:

   ```
   python tools/make_cover.py P2 "Title line 1" "Title line 2" --subtitle "Topic · Method" --art images/p2/picture.png --out images/covers/p2.png
   ```

4. On the [[main page|Blog-Robotica-de-Servicio]]: put the cover in the shelf (replace the "Coming soon" cell and add a new one after it) and add a row to the practices table.
5. Add the page to `_Sidebar.md`.
