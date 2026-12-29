# Spec Delta

## Purpose

Creates simulation models from CAD data.

## ADDED Requirements

### Requirement: Wings from CAD
The import SHALL let the user mark wings and control surfaces, and SHALL draft strips from their shape, marked as estimates.

#### Scenario: Imported wing
- **WHEN** a CAD aircraft with two wings is imported
- **THEN** the file contains strips with the span and chord of the shape within 2 percent
