Course wiki for **Service Robotics** (Robótica de Servicio, URJC). Each practice has its own article: what the problem was, how it was solved, what was measured and what did not work.

## Practices

<table>
<tr>
<td align="center" width="200"><a href="P1-Localized-Vacuum-Cleaner"><img src="images/covers/p1.png" width="180" alt="P1 · Localized Vacuum Cleaner"></a></td>
<td align="center" width="200"><a href="P2-Rescue-People"><img src="images/covers/p2.png" width="180" alt="P2 · Rescue People"></a></td>
<td align="center" width="200"><a href="P3-Autoparking"><img src="images/covers/p3.png" width="180" alt="P3 · Autoparking"></a></td>
<td align="center" width="200"><a href="P4-Amazon-Warehouse"><img src="images/covers/p4.png" width="180" alt="P4 · Amazon Warehouse"></a></td>
<td align="center" width="200"><a href="P5-Monte-Carlo-Localization"><img src="images/covers/p5.png" width="180" alt="P5 · Monte Carlo Localization"></a></td>
<td align="center" width="200"><a href="P6-End-to-End-Visual-Control"><img src="images/covers/p6.png" width="180" alt="P6 · End to End Visual Control"></a></td>
</tr>
<tr>
<td align="center"><a href="P1-Localized-Vacuum-Cleaner"><b>P1 · Localized Vacuum Cleaner</b></a></td>
<td align="center"><a href="P2-Rescue-People"><b>P2 · Rescue People</b></a></td>
<td align="center"><a href="P3-Autoparking"><b>P3 · Autoparking</b></a></td>
<td align="center"><a href="P4-Amazon-Warehouse"><b>P4 · Amazon Warehouse</b></a></td>
<td align="center"><a href="P5-Monte-Carlo-Localization"><b>P5 · Monte Carlo Localization</b></a></td>
<td align="center"><a href="P6-End-to-End-Visual-Control"><b>P6 · End to End Visual Control</b></a></td>
</tr>
</table>

| # | Practice | Topics | Status |
|---|---|---|---|
| P1 | [Localized Vacuum Cleaner](P1-Localized-Vacuum-Cleaner) | Map registration, coverage planning (BSA), path following | Finished |
| P2 | [Rescue People](P2-Rescue-People) | GPS/UTM, coverage search, rotated Haar detection, battery | Finished |
| P3 | [Autoparking](P3-Autoparking) | Ackermann kinematics, lidar, rectangle fitting, Hybrid A* / Reeds-Shepp | Finished |
| P4 | [Amazon Warehouse](P4-Amazon-Warehouse) | OMPL, inflated obstacles, footprint checking, SE2 / Reeds-Shepp, narrow passages | Draft |
| P5 | [Monte Carlo Localization](P5-Monte-Carlo-Localization) | Particle filter, AMCL, likelihood field, KLD sampling, kidnapped robot | Finished |
| P6 | [End to End Visual Control](P6-End-to-End-Visual-Control) | Behaviour cloning, expert driver, PilotNet, domain randomization, GRU memory, ONNX | Finished |

## Reference

Articles that are not tied to one practice. They are added when something turns out to be useful in more than one place.

*None yet.*

## About this wiki

- **One article per practice**, named `P<number>-<Title>`. Start from the [[Practice template|Practice-Template]].
- **Every article opens with a summary box** (exercise, topics, code, status) and a table of contents.
- **Numbers are measured**, and the article says how. Things that were tried and did not work stay in.
- **Images** go in `images/p<number>/`. Covers for this page go in `images/covers/`.

To add a practice, see [Adding a practice](Practice-Template#adding-a-practice).
