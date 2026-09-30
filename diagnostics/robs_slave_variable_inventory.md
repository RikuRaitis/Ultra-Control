# RobSlave reserved-variable migration inventory

Source analysed: `C:\Users\rikut\Documents\test55\test55\Source Files` on 2026-09-28.

The RC7 b-CAP guide reserves indexes 0 through 9 for every global type
(`I`, `F`, `D`, `V`, `P`, `J`, `T`, and `S`) when RobSlave is used. The
project currently uses the following reserved variables.

| Source | Current global | Proposed unused replacement | Use found in |
| --- | --- | --- | --- |
| `iGI_CommandNoReply` | `I0` | `I100` | `init_0.pac`, `panel.pnl` |
| `iGI_Status` | `I1` | `I101` | 10 PAC files and `panel.pnl` |
| `iGI_BCodeFound` | `I2` | `I102` | `init_0.pac`, `panel.pnl` |
| `iGI_InputActivated` | `I3` | `I103` | `init_0.pac`, `manual_input.pac`, `panel.pnl` |
| `iGO_CommandNo` | `I4` | `I104` | `init_0.pac`, `panel.pnl` |
| unnamed / intentionally unused | `I5` | Do not assign | header only |
| `iGO_BCodeReadEnd` | `I6` | `I106` | `init_0.pac`, `panel.pnl` |
| `iSpeedSmallPack` | `I7` | `I107` | 5 PAC files and `panel.pnl` |
| `iInputActivated` | `I8` | `I108` | 3 PAC files |
| `iCamRun` | `I9` | `I109` | 6 PAC files |
| `fGI_Cam_X` | `F1` | `F100` | 9 PAC files and `panel.pnl` |
| `fGI_Cam_Y` | `F2` | `F101` | 9 PAC files and `panel.pnl` |
| `fGI_Cam_Z` | `F3` | `F102` | 13 PAC files and `panel.pnl` |
| `fGI_Cam_R` | `F4` | `F103` | 4 PAC files and `panel.pnl` |
| `fCamRun_X` | `F5` | `F104` | 5 PAC files and `panel.pnl` |
| `fCamRun_Y` | `F6` | `F105` | 5 PAC files and `panel.pnl` |
| `fCamRun_R` | `F7` | `F106` | 5 PAC files and `panel.pnl` |
| `fTemp_1` | `F8` | `F107` | `turn.pac` |
| `fTemp_2` | `F9` | `F108` | `turn.pac` |
| `pSkip` | `P[9]` | `P[100]` | 5 PAC files |
| `sPosName` | `S0` | `S10` | `panel.pnl` |
| Panel 3 function-key bindings | `S1`, `S2`, `S3` | `S11`, `S12`, `S13` | `panel.pnl` lines 612-614 |

`I100` through `I109`, `F100` through `F108`, `P[100]`, and `S10` through
`S13` do not occur in the received source files. They are suggested targets,
not a claim that their current controller values are unimportant. Validate them
against the live variable table before changing the project.

## Scope of the edit

The aliases above are declared in `var_tab.h`. Changing the matching
`#define` entries updates every PAC program that includes that header. Do not
search and replace aliases inside PAC programs individually.

The TP panel needs one additional direct edit: its three `add_widget` bindings
currently name `S1`, `S2`, and `S3`; they are not aliases from `var_tab.h`.

No robot motion, tool/work data, I/O allocation, or controller parameter is
changed by this source-only edit. However, this is still a production-machine
program change and must be validated with its original functions before any
controller transfer.
