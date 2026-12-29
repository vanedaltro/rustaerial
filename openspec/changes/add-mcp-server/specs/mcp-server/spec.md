# Spec Delta

## Purpose

Offers simulator operations through the Model Context Protocol.

## ADDED Requirements

### Requirement: Tools
The server SHALL offer tools to load, check, change, run, read, draw and convert models.

#### Scenario: Complete task
- **WHEN** an assistant is asked for the hover throttle of the example
- **THEN** it finds the value with the tools alone

### Requirement: Compact answers
Answers SHALL state units and SHALL stay below a size limit, with a way to fetch more.

#### Scenario: Long recording
- **WHEN** a result has 100,000 rows
- **THEN** the answer has a summary and a thinned curve, and says how to get a part in full

### Requirement: File limits
The server SHALL only read and write inside allowed folders.

#### Scenario: Include outside
- **WHEN** a model includes a file outside the allowed folders
- **THEN** loading is refused and the path is named

### Requirement: Resource limits
Runs SHALL have limits on time and memory, and SHALL be cancellable.

#### Scenario: Endless run
- **WHEN** a run exceeds its time limit
- **THEN** it stops and returns what it has, marked as incomplete

### Requirement: Local by default
The server SHALL open no network port unless asked, and then only locally and with a token.

#### Scenario: HTTP without a token
- **WHEN** a request arrives without the token
- **THEN** it is refused

### Requirement: Schema and guides
The server SHALL provide the format schema and short guides as resources.

#### Scenario: Writing a model
- **WHEN** an assistant asks for the format
- **THEN** it receives the schema of the running version
