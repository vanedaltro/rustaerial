# Proposal

## Why

A simulator without models is of no use, and people already own MuJoCo files. One file that both simulators open lets them try rustaerial without giving anything up.

## What Changes

- Read the MuJoCo XML elements listed in `docs/mjcf-support.md` for this change.
- Define the aerial block, in portable and plain form, with a published schema.
- Read URDF, and convert between the forms without losing anything.
- Report mistakes with file, line, element and a suggestion.

## Capabilities

### New Capabilities

- `model-files`: reading, checking and writing models

### Modified Capabilities

None.

## Impact

New crate `rustaerial-format`. Fixes the format that users will write, so changes later are costly.
