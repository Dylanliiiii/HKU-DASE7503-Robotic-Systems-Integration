# HKU DASE7503 Robotic Systems Integration

This repository collects course materials and coursework for **DASE7503 Robotic Systems Integration** at The University of Hong Kong.

## Course Introduction

The course covers the integration of robotic hardware and software, including sensors, actuators, control systems, simulation, ROS programming, localisation and navigation, computer vision, and programmable logic controllers. Tutorials, laboratory work, an individual assignment, and a group project provide practical experience in building robotic systems.

## Materials

| Folder | Contents |
| --- | --- |
| `Lecture Notes/` | Course outline, schedule, lecture slides, and Chinese study materials |
| `Tutorial/` | Tutorial handouts, supporting models, and available demonstrations |
| `Lab/` | PLC laboratory instructions |
| `Assignment/` | Assignment briefs and individual coursework |
| `Group Project/` | Robot hardware, software, deployment materials, reports, and deliverables |
| `Final Exam/` | Past paper and personal revision materials |

See the [group project README](Group%20Project/README.md) for the final robot implementation, report, and deployment documentation.

## Assessment

| Assessment | Weight in the final course mark |
| --- | --- |
| Individual assignment | 15% |
| Hands-on robotic integration project | 40% |
| Participation and attendance | 5% |
| Written examination | 40% |

Source: [Course description and schedule](Lecture%20Notes/00-2%20-%20DASE7503%20RSI%20-%20course%20description%20and%20schedule_2026-27%20%28Sem%201B%29.pdf), page 3. The [assignment brief](Assignment/DASE%207503%20Assignment.pdf) allocates 50 marks to Q1, 30 marks to Q2(i), and 20 marks to Q2(ii), corresponding to 7.5%, 4.5%, and 3% of the final course mark.

## Individual Assignment Feedback

Teacher feedback released on 6 December 2026 is saved in `Assignment/Feedback/`:

- [Marked assignment](Assignment/Feedback/DASE7503%20Individual%20Assignment.pdf)
- [Q1 comments](Assignment/Feedback/Li%20Yuntong%20-%20Q1%20Comments.pdf)

The Q1 comments report **B+**. The teacher positively assessed the shape, pose-based closed-loop control, and straightness/stability of the drawing. The stated issue is that the pen service trace contains **four separate pen-down intervals**, interrupting a single continuous stroke. The submitted code lifts and lowers the pen between the four entries in `STROKES`.

For Q2(ii), the marked assignment asks for an explicit explanation of why fixed open-loop PWM cannot compensate for load changes, and a more detailed PID gain-tuning procedure, including overshoot or oscillation from excessive proportional gain and adjustments needed for stability.

The supplied Q1 brief describes the target path and dimensions but does not explicitly state a single-stroke requirement. The feedback applies this criterion; its basis would need to be checked against any classroom instructions or additional marking rubric. Neither feedback file provides an overall numerical assignment mark. Moodle still displayed “Not graded” when checked on 6 December 2026, so the Q1 letter grade should not be treated as a confirmed overall assignment grade.

An additional arithmetic typo identified during review is `4743` in the submitted average-speed calculation. The table ends at **3743 counts**, giving `60 × 3743 / (5000 × 0.9) = 49.91 RPM`. The teacher did not explicitly identify this typo as a deduction. The original submission and feedback files are preserved as received.

## Large Local Files

Operating system images, local development environments, large tutorial and project videos, and the oversized whole-robot STEP export are retained locally. The repository includes the course documents, coursework, project source code, and native CAD files.
