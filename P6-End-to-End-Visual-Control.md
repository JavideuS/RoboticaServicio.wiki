# P6 · End to End Visual Control


|                     |                                                                                                                                                       |
| --------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Exercise**        | [End to End Visual Control](https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/end_to_end_visual_control/), Robotics Academy         |
| **Topics**          | Behaviour cloning, expert driver, PilotNet, ResNet18, domain randomization, GRU memory, ONNX deployment                                               |
| **Code**            | [`p6/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p6)                                                                                    |
| **Models and data** | [Models](https://huggingface.co/JavideuS/f1-follow-line-e2e) · [Dataset](https://huggingface.co/datasets/JavideuS/f1-follow-line-e2e) (Hugging Face) |
| **Status**          | Finished                                                                                                                                              |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]]

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [The car and the circuits](#3-the-car-and-the-circuits)
4. [The data](#4-the-data)
5. [More from the same images](#5-more-from-the-same-images)
6. [The networks](#6-the-networks)
7. [Memory: a GRU per patch](#7-memory-a-gru-per-patch)
8. [Deploying](#8-deploying)
9. [What each step gave](#9-what-each-step-gave)
10. [Problems found](#10-problems-found)
11. [Results](#11-results)
12. [Models and dataset](#12-models-and-dataset)
13. [Limitations and future work](#13-limitations-and-future-work)

---

## 1. Goal

A Formula 1 car has to follow the red line of a circuit with **only its front camera**: the image goes into a neural network, and the network gives the linear speed v (m/s) and the angular speed w (rad/s). The network is uploaded to the exercise page as an **ONNX** file together with `code.py`. The statement asks for:

- **behaviour cloning**: a dataset driven by an expert, a model (PilotNet first, then a comparison with a ResNet), and its training,
- **my own dataset** from my own expert, with variety (start positions, circuits, both directions), and **not on the Simple circuit**,
- a car that drives **several circuits**, as fast as possible, close to the line, with few oscillations, and that is robust when it loses the line.

**Simple is the evaluation circuit.** Data from it would leak the test into training, so none of my own data comes from it: the models have to show that they generalize to a circuit they have never seen.

![What the network sees](images/p6/crop.png)

*Left: the camera image (640 × 480). The top 47 % is sky and is cut. Right: what the network gets, resized to PilotNet's 200 × 66.*

## 2. Pipeline

```
 camera 640×480 ─► cut the sky, resize to 200×66 ─► network (ONNX) ─► v, w ─► car
                                                       ▲      │
                                                       └──────┘ memory (GRU), to the next image
```


| File                                                     | What it does                                                                                                         |
| ---------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `code.py`                                                | The file uploaded to the exercise: runs the ONNX model on each new image, carries its memory, draws a dashboard      |
| `preprocess.py`                                          | The crop and resize,**shared by training and `code.py`** (a copy inside `code.py`, so it is the only file to upload) |
| `expert/expert.py`                                       | The expert: a line follower that only looks at the image                                                             |
| `expert/record.py`                                       | Drives the car with the expert, pushes it off the line now and then, saves images and labels                         |
| `train/train.py`, `model.py`, `dataset.py`, `balance.py` | Training of PilotNet / ResNet18 on images                                                                            |
| `train/randomize.py`, `viewpoint.py`                     | Random looks and new viewpoints for the training images (section 5)                                                  |
| `train/temporal.py`                                      | The memory stage: a GRU trained on clips (section 7)                                                                 |
| `train/export_onnx.py`                                   | Export to ONNX, with the crop stored in the file                                                                     |

The work went in this order: first a PilotNet on the course dataset as it is (the baseline), then an expert and my own data, then ways to make the network robust to circuits it has not seen (random looks, new viewpoints), then memory, and at the end the deployment in `code.py` and the publication of models and data.

## 3. The car and the circuits


|         | Measured in the simulator                                                                                                                           |
| --------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| Camera  | 640 × 480,**20 images per second**, horizon at the middle row                                                                                      |
| Control | v and w are applied along the car's nose. On the ground,\|w\| under ~0.07 rad/s does not turn the car at all (friction)                             |
| Slopes  | Where the road falls away, the car**takes off** and flies (up to a metre or more) along its nose. On a crest it can leave nose-up and keep climbing |


| Circuit                           | Role                                                                                                                                   | On the exercise page |
| ----------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- | ---------------------- |
| Simple                            | **test** (never in my data)                                                                                                            | yes                  |
| Montmeló, Montreal, Nürburgring | training and validation, both directions                                                                                               | yes                  |
| Monaco                            | **development**: slopes, a hairpin, barriers that hide the line. Used to find what fails, no training data from it in the final models | no                   |
| Spa                               | a long final check (11 km), run once                                                                                                   | no                   |

Monaco and Spa are not offered on the exercise page. I drove them in the same simulator, launched from the exercise's own image, which includes them.

## 4. The data

### The course dataset

The course gives a dataset of **50,000 images** with their v and w, already balanced in w (10,000 images in each band), v between 4 and 7 m/s. The images carry no circuit name, so I don't know which circuits it covers. The rule applies to my own data; this dataset is used as it is given.

Two things about it mattered:

- It is stored in parts that are **ordered by w** (one part per steering band). A validation split taken from it is uneven and its losses misled me at first: the ranking of models on it did not match the ranking in the simulator. Validation is done on my own laps instead.
- A network trained only on it (the baseline) completes the four page circuits, but far from the line (section 11).

### An expert that only looks at the image

To make my own data I needed an expert. I measured the rule the course dataset was driven with, from its labels (8,000 images), and wrote it as a line follower:

- **w** is proportional to how far the line is from the centre of the image on a row just below the horizon: w = −3.3 × offset (offset from −1 at the left edge to +1 at the right edge), at most ±2 rad/s.
- **v** falls from 6.9 m/s with the line centred to 4 m/s: v = 6.9 − 60 × |offset| on a row slightly lower.

It agrees with the course labels with R² **0.95 for w** and **0.90 for v**, so both datasets say the same thing for the same image and can be trained together.

![The expert](images/p6/expert.png)

*a. The look-ahead row (dashed) and the offset of the line from the centre (arrow): here the line is to the left, so w is positive (turn left). b. In Monaco two stretches of track can be in view. The expert keeps only the connected piece of line that passes closest to the car.*

Two additions came from Monaco and change almost nothing on the flat circuits:

- **Own line.** The red is split into connected pieces, and only the one that passes closest to the bottom centre of the image is followed (figure b).
- **Look-ahead by width.** When the car flies, the fixed look-ahead row shows the road 18 m ahead instead of 2 m and the car cuts the bend. The line has a fixed real width, so its width in the image tells the distance: the look-ahead row is moved down until the line is at least 22 px wide. That keeps the look-ahead at about 1.8 m whatever the camera height.

The most important property is that **the expert depends on the image only** (no memory, no derivative). It can therefore label *any* image afterwards, whoever was driving when it was taken. The rest of this section and section 5 rely on that.

### Recording: pushes and both directions

A car that never leaves the line never shows how to come back to it. While recording, the expert is **pushed** now and then: an extra w of 0.4 to 0.8 rad/s, either way, for 0.3 to 0.9 s, every 2 to 5 s, a different pattern for each seed. The saved label is always the expert's own answer to the saved image, never the push, so those images teach the way back. (Pushes of 1.5 rad/s or more made the expert lose the line.)


|                                                 | Laps                                               | Images |
| ------------------------------------------------- | ---------------------------------------------------- | -------- |
| Training                                        | Montmeló, Montreal, Nürburgring, 3 laps each way | 32,453 |
| Validation                                      | one more lap of each, clockwise                    | 5,423  |
| Test (not used for training or choosing models) | Simple, 4 laps clockwise + 1 reversed              | 4,583  |
| Monaco (recorded, not used by the final models) | 36 stretches from 12 starts                        | 10,593 |

Images are saved 10 per second. Every lap was checked: the saved label equals the expert's answer to the saved image, no image is missing, unreadable or repeated, and the car stayed on the road (at most 0.35 m from the line on the flat circuits).

### Simple stays out

At first my own data had laps of all four page circuits, Simple included, and I chose models with a Simple lap as validation. Once it was clear that Simple is the evaluation circuit, I **removed every Simple image** (laps and the views made from them), recorded **counter-clockwise laps** of the other three circuits instead, moved validation to those circuits and trained everything again. Section 11 shows what it cost: nothing.

One honest caveat: the expert's settings (look-ahead, gains) were checked on every circuit, Simple included. No image or label of Simple is in my data, but the expert was not designed blind to it.

## 5. More from the same images

### Steering balance and mirroring

Most of a lap is straight. Each training image is drawn with a probability that depends on its w band (0.2 rad/s wide): rare bands more often, at most 10 times more. Half of the images are mirrored (and their w changes sign), and brightness, contrast and noise are changed a little.

### Random looks

Monaco's asphalt, kerbs and line colour are not those of the training circuits. A test on Monaco images, with networks that had never seen Monaco, showed how much of the error was just the look: steering error 0.56 rad/s for PilotNet on the images as they are, **0.06** when only the red line was left in the image. So the network should not depend on the look of the circuit.

![Random looks](images/p6/looks.png)

*Each training image has an 80 % chance of a random look: the line is found by its redness and kept in place, and everything else is changed (brightness and colour of the background, texture at three sizes, random flat shapes, the brightness and tint of the red). The background is never allowed to become red enough to look like a second line.*

I also tried giving the network only the redness of each pixel, as a fixed first layer. It did about as well as the random looks, but it throws away everything except the line; the random looks were kept.

### New viewpoints

Even with random looks, the networks failed at the same place in Monaco: the worst images were **tight corners within 1 to 2 m of the car**, which the flat circuits never have, and views from a tilted or raised camera (the car flying).

Since the expert can label any image, I made new images from the recorded ones. Every pixel of the new image looks at a point of the ground, and its colour is taken from where that point was in the old image. Each view has, at random:

- the car moved sideways (σ 0.10 m) and turned (σ 7°),
- the camera pitched (σ 2°), rolled (σ 3°), and in 40 % of them raised (up to 0.6 m),
- in 60 % of them, a **corner added**: the road bent with a radius of 0.2 to 6 m, 20° to 120°, starting 0.2 to 4 m ahead.

The expert labels the result. Views where the line is cut by the edge of what the old image saw, or is out of view, are dropped.

![Views](images/p6/views.png)

*Left: recorded images and the expert's w. Right: views made from them, labelled again by the expert. Parts of the ground the camera never saw are filled with the road's colour (the flat wedges at the sides).*

The ranges were chosen after looking at the Monaco failures, which is one reason Monaco counts as a development circuit and not as a test. In total there are 26,684 views from my laps and 17,891 from the course dataset.

## 6. The networks

All networks take the cut and resized image (200 × 66, RGB, 0–255) and give v and w in real units. **Pixel scaling and the conversion of the outputs to m/s and rad/s are part of the model**, so they are exported with it and `code.py` cannot get them wrong.


|                   | PilotNet                                                     | PilotNet BN                       | ResNet18                                        |
| ------------------- | -------------------------------------------------------------- | ----------------------------------- | ------------------------------------------------- |
| Body              | 5 convolutions (24, 36, 48 of 5×5 stride 2; 64, 64 of 3×3) | the same, with batch norm and ELU | ImageNet-pretrained trunk                       |
| Head              | dense 100, 50, 10, 2                                         | the same, dropout 0.2             | 1×1 conv to 64 channels, flatten, dense 256, 2 |
| Parameters / ONNX | ~250 k / 1 MB                                                | ~250 k / 1.1 MB                   | 11.6 M / 46 MB                                  |
| Role              | the baseline, as in the paper (Bojarski et al. 2016)         | the final model                   | the comparison                                  |

**ResNet18 without global pooling.** A ResNet ends with a global average pool, which throws away *where* things are in the image; but where the line is, is the whole answer. Instead, a 1×1 convolution shrinks the last 512 channels to 64 and the small map (3 × 7) is flattened into the head, keeping the layout.

**Training.** Loss: mean squared error of v and w, each divided by its standard deviation. AdamW, one-cycle learning rate (10⁻³ for PilotNet, 3·10⁻⁴ for ResNet18), batch 128, up to 30 epochs, stopping after 8 without improvement on the validation laps. The data: the course dataset, my training laps, the views of both, with the random looks.

## 7. Memory: a GRU per patch

### Why

One image cannot tell the way when the line is nearly or fully out of view. In Monaco's hairpin, only a small piece of line is left at the bottom left of the image, and then none. The expert says "turn as hard as possible" (+2 rad/s) until the last moment; the networks fell to 1.7, 1.3, 0.7 rad/s, lost the line and stopped. Keeping the last command when the line disappears did not help: the command was already wrong before.

With memory the network can use what it saw just before.

### The model

The memory block comes from an earlier project of mine, where I had written a **GRU cell per patch** (`TemporalGRU`) to carry video features over time. It fits PilotNet well: its last convolution gives a row of **18 patches** (1 × 18) of 64 values, each one looking at a vertical strip of the image. One GRU cell, shared by all patches, carries what each patch saw in earlier images:

```
 image ─► convolutions ─► 18 patches × 64 ──(+)──► output layers ─► v, w
                                │            ▲
                                └─► GRU ─────┘ × scale (starts at 0)
                                     │ ▲
                                     ▼ │ memory (18 × 64), to the next image
```

- The trained PilotNet is kept and its **convolutions are frozen**. Only the GRU and the output layers are trained.
- What the GRU says is **added** to what the convolutions see, multiplied by a learned scale that **starts at zero**. With an empty memory (and at the start of training) the network drives exactly as before: memory can only add.
- The memory starts at zero when the car starts.

For ResNet18 it is the same, on its 21 patches (3 × 7).

### Teaching it to remember

In my laps the line is almost never out of view, so on plain laps the GRU would learn nothing. It is trained on **clips of 20 images** (2 s at 10 images per second):

- consecutive images of my laps,
- one third **still clips**: one view repeated, so the output layers do not forget the tight corners of section 5,
- in **half of the clips the line is hidden** for 1 to 8 images: all of it, only its far part, or one side. The label stays the expert's answer to the full image.

![A clip with the line hidden](images/p6/hidden.png)

*A training clip (network input size). From 0.3 s to 0.5 s the line is painted over with the road behind it, but the label is still the expert's w for the full image: the network can only get it right by remembering.*

On held-out clips (earlier version), the steering error with the line **hidden** went from 0.93 rad/s (no clip training) to 0.19 (the same clip training without memory) and **0.11 with memory**; with the line visible all three are between 0.02 and 0.035.

### 20 images per second, clips at 10

The camera gives 20 images per second, but the clips were at 10. Feeding the memory every image would make it count time twice as fast. So `code.py` keeps **two memories that take turns**: each image updates one of them, so each memory sees every second image, at the 10 per second it was trained on.

## 8. Deploying

**The ONNX file.** Exported with opset 17. Inputs: `image`, float32 (1, 3, 66, 200), RGB 0–255; for the models with memory also `hidden` (1, 18, 64), zeros at the start. Outputs: `vw` and `hidden_out`, the memory for the next image. The GRU is written out as its equations, since ONNX has no GRU cell. The crop the model was trained with is stored in the file's metadata, and `code.py` reads it from there, so the crop can never differ from training. After export the ONNX outputs are compared with PyTorch's (differences under 10⁻⁶).

**`code.py`.** One file to upload with the model. Its `Network` class looks at the model's inputs: if it has `hidden`, it carries the two memories; if not, it just runs the image. The exercise loop runs faster than the camera (about 50 times a second), so the same image would arrive several times: `Network` only runs on **new** images, otherwise it keeps the last command. Inference takes under 1 ms for PilotNet and about 1.4 ms for ResNet18 on a GPU.

ONNX Runtime asks for CUDA only if the container really has a GPU: the version in the exercise image **crashes** (segmentation fault) when CUDA is requested without one, which is what the page's own example does.

**The dashboard.** The exercise's minimap rounds the odometry to whole metres, so `code.py` draws its own debug image:

![Dashboard](images/p6/dashboard.png)

*Left: the camera with the line-error mark, and below it what the network gets. Right: the car's track this lap, coloured by line error; v and w over the last 10 s; laps and how often the line was lost. The car is driven by the camera alone: the odometry is only drawn.*

On long laps the track has tens of thousands of points and redrawing them slowed the loop down (150 ms per frame by the end of Spa), so past 3,000 points every second point is dropped.

## 9. What each step gave

During development, Monaco showed what each step was worth. These are the earlier versions (still trained with Simple laps), but Monaco was never in their data, and what they show is the effect of each step:


| Step                | Steering error on Monaco images (PilotNet BN) | In the simulator, Monaco                             |
| --------------------- | ----------------------------------------------- | ------------------------------------------------------ |
| Course dataset only |                                               | lost the line after 9 m                              |
| + my own laps       | 0.56 rad/s                                    | lost at 83–252 m, far from the line                 |
| + random looks      | 0.09                                          | centred until the hairpin (362 m), lost there        |
| + new viewpoints    | 0.044                                         | still lost at the hairpin                            |
| + memory            |                                               | **through the hairpin 6 times out of 6**, 1 full lap |

On the flat circuits my own laps were the biggest step: on the validation laps the steering error went from 0.096 to 0.040 rad/s with PilotNet BN (0.107 to 0.031 with ResNet18).

![Memory at the hairpin](images/p6/memory.png)

*The same network and training with and without memory, Monaco. Both drive the same until the hairpin (~360 m). When the line leaves the view, the network without memory lets go of the turn (w falls and changes sign) and loses the line for good. With memory it keeps turning (~1.6 rad/s) through the gap, finds the line again and goes on.*

## 10. Problems found


| Symptom                                                      | Cause                                                                                              | Fix                                                                                     |
| -------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------- |
| Model rankings on the course data didn't match the simulator | Its parts are ordered by w: the validation split was uneven                                        | Validate on my own laps                                                                 |
| `code.py` crashed at start on a container without GPU        | ONNX Runtime crashes when CUDA is requested without a GPU                                          | Ask for CUDA only if a GPU is there                                                     |
| The page's minimap is inaccurate                             | It rounds the odometry to whole metres                                                             | Own dashboard in`code.py` (section 8)                                                   |
| Expert turned towards the wrong line in Monaco               | Two stretches of track in view                                                                     | Follow only the own line (section 4)                                                    |
| Expert cut bends after crests                                | The car flies, the fixed row looks 18 m ahead                                                      | Look-ahead by line width (section 4)                                                    |
| Networks failed Monaco's look                                | Different asphalt and red                                                                          | Random looks (section 5)                                                                |
| Networks failed tight corners                                | The flat circuits have none that tight                                                             | New viewpoints (section 5)                                                              |
| Networks lost the line in the hairpin                        | Only a sliver of line, then none; one image can't tell                                             | Memory (section 7)                                                                      |
| After the hairpin the car sometimes climbs for ever          | The simulator moves the car along its nose: once nose-up it keeps rising, v and w can't correct it | None: a Monaco lap depends on landing flat                                              |
| Simple laps in my own data                                   | The evaluation circuit leaked into training                                                        | Removed, counter-clockwise laps of the others instead, everything retrained (section 4) |
| Spa's start position faces across the road, no line in view  | The start in the simulator's configuration                                                         | Start turned along the road (Spa isn't on the page anyway)                              |
| The loop slowed down on long laps                            | Redrawing the whole track each frame                                                               | Thin the track past 3,000 points                                                        |
| Memory would count time twice as fast                        | Camera at 20 images per second, clips at 10                                                        | Two memories taking turns, new images only                                              |

## 11. Results

All the numbers are from laps in the simulator with `code.py` as it is uploaded. **Line error** is how far the line is from the centre of the image on a row near the bottom, as a fraction of half the image width (0: centred, 1: at the edge); the expert itself, driving with the same camera, is the reference. An earlier PilotNet + GRU (before the Simple retraining) was also tried on the exercise page and completed all four of its circuits.

### Simple (never seen)

Mean of 2 laps (baseline: 3, clockwise only).


|                                                    | Lap (s) | Line error | Reversed lap (s) | Line error |
| ---------------------------------------------------- | --------- | ------------ | ------------------ | ------------ |
| Expert                                             | 90.1    | 0.089      |                  |            |
| **PilotNet + GRU** (final)                         | 90.2    | **0.086**  | 94.5             | 0.123      |
| ResNet18 + GRU                                     | 89.7    | 0.095      | 91.3             | 0.107      |
| PilotNet baseline (course data only)               | 86.6    | 0.121      |                  |            |
| *earlier PilotNet + GRU, trained with Simple laps* | *91.0*  | *0.092*    | *96.2*           | *0.141*    |

The final model drives Simple as well as the expert, and **better than the earlier version that had trained on Simple**. Two reasons: both are close to what copying the expert can give (the difference is about 2 pixels), and the counter-clockwise laps of the other circuits that replaced Simple taught more than Simple did, which shows most on Simple reversed (0.141 → 0.123). The baseline is a little faster but further from the line, and the course dataset may contain Simple: its circuits are not listed.

![Laps](images/p6/maps.png)

*Top: the final model on Simple, both ways, coloured by line error. Bottom: Monaco. PilotNet + GRU completes the lap; ResNet18 + GRU loses the line at the hairpin (grey: the full lap, for reference).*

### The training circuits

One lap each way, lap time and line error.


|                    | Montmeló      | reversed       | Montreal       | reversed       | Nürburgring   | reversed       |
| -------------------- | ---------------- | ---------------- | ---------------- | ---------------- | ---------------- | ---------------- |
| Expert             | 146.2 s, 0.071 |                | 246.4 s, 0.058 |                | 106.0 s, 0.072 |                |
| **PilotNet + GRU** | 145.8 s, 0.066 | 145.3 s, 0.062 | 252.5 s, 0.065 | 251.0 s, 0.065 | 106.6 s, 0.075 | 108.0 s, 0.080 |
| ResNet18 + GRU     | 145.0 s, 0.079 | 147.4 s, 0.078 | 257.7 s, 0.076 | 273.6 s, 0.102 | 108.3 s, 0.092 | 108.0 s, 0.095 |
| PilotNet baseline  | 158.1 s, 0.148 |                | 324.6 s, 0.185 |                | 118.5 s, 0.130 |                |

Every lap was completed. PilotNet + GRU keeps the expert's pace and accuracy. ResNet18 is as fast but a little less precise. The baseline, which never had laps of these circuits from my expert, is slower (about 30 % on Montreal) and two to three times as far from the line.

### Monaco

Monaco is the development circuit and has no data in the final models' training. PilotNet + GRU got **through the hairpin in 3 runs out of 3** and **completed 1 lap** (191.3 s). In the other two it left the hairpin nose-up and kept climbing (4 m above the road by 480 m) until the line left the view: the simulator problem of section 10, not a steering error. ResNet18 + GRU lost the line at the hairpin in all 3 runs, as did the baseline.

### Spa

Spa was run once, at the end of development, with the earlier versions (before Simple was removed). It is 11 km long, and a lap takes about 45 minutes. **PilotNet + GRU completed the lap** (2,739.6 s) without ever losing the line. So did the earlier PilotNet BN and ResNet18 *without* random looks or viewpoints, so Spa does not show that those are needed: its line is wide and its corners gentle. The evidence for them is Monaco only. What Spa did show is speed: the expert averages 5.65 m/s and laps in 1,931 s, while every network stayed near 4 m/s, the minimum speed of the data.

### PilotNet or ResNet18?

PilotNet + GRU is the final model. On the circuits I tested, ResNet18 is no better: as fast, a little further from the line, and it never got through Monaco's hairpin. It is 40 times bigger (46 MB against 1.1 MB) and twice as slow, although at 1.4 ms both are far below the camera's 50 ms between images. With images this simple (a red line on grey asphalt), ImageNet features bring little.

Full video: [https://youtu.be/ORRwrRWOo2Q](https://youtu.be/ORRwrRWOo2Q)

## 12. Models and dataset

Both are published on Hugging Face under the Apache 2.0 licence:

- **[Models](https://huggingface.co/JavideuS/f1-follow-line-e2e)**: `pilotnet_gru` (final), `resnet18_gru` and `pilotnet_baseline`, each as an ONNX file, with `code.py`. The model card has the inputs and outputs, a short example of how to drive with the memory, and the results above.
- **[Dataset](https://huggingface.co/datasets/JavideuS/f1-follow-line-e2e)**: the camera images (640 × 480 PNG) with the expert's v and w, the circuit, direction and seed. Splits: `train`, `validation`, `test` (Simple), `monaco`, and the generated views as a second configuration, each view with the parameters it was made with.

## 13. Limitations and future work

- **No DAgger.** The expert can label any image, which is exactly what DAgger needs: let the network drive, label what it sees, train again. The viewpoints and pushes cover part of that, but driving with the network itself would show its own mistakes.
- **Simple reversed** is the worst of the test laps (error 0.123): the long straight right after the start is driven off-centre (the dark stretch in the map). I have not found why.
- **The course dataset's circuits are unknown**, so it may contain Simple; and the expert's settings were checked on every circuit. My own data has no Simple at all, but the test is not completely blind.
- **Memory only matters in one place.** On the flat circuits it makes no difference (without it PilotNet laps Simple in 86.2 s with error 0.082). It costs nothing, since an empty memory gives the network without it, and it is what gets the car through Monaco's hairpin.