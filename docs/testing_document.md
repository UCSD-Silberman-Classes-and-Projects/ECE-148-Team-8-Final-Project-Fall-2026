

| Test | Markers to present | Expected result | Our result |
| :---- | :---- | :---- | :---- |
| Correct lap | S → A → B → C → F | Valid lap; one lap time recorded. |  |
| Skip A | S → B → C → F | Invalid when B appears; no valid lap time. |  |
| Skip B | S → A → C → F | Invalid when C appears. |  |
| Skip C | S → A → B → F | Invalid when FINISH appears. |  |
| Wrong order | S → B → A → C → F | Invalid; showing A afterward does not repair the attempt. |  |
| Finish immediately | S → F | Invalid because checkpoints are missing. |  |
| No START | A → B → C → F | No lap begins and no lap time is recorded. |  |
| No FINISH | S → A → B → C | Waits for FINISH; does not report a completed lap. |  |
| Repeated markers | S → S → A → A → B → C → F | Valid lap; repeated current markers do not advance the sequence or restart the timer. |  |
| Two consecutive laps | Perform the correct sequence twice, including START each time | Two separate completed laps and lap times. |  |
| Place markers over time on the track and only stops when it sees all three markers and then stops. Ask Fay or Hriday for explanation (this will be our final demo) | This is done :)))) |  |  |

