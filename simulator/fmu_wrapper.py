from math import isfinite
from tempfile import TemporaryDirectory
from time import perf_counter

from fmpy import extract, read_model_description
from fmpy.fmi1 import FMICallException
from fmpy.fmi2 import FMU2Slave


_FMI_TYPES = {
    "Real": ("Real", float),
    "Integer": ("Integer", int),
    "Enumeration": ("Integer", int),
    "Boolean": ("Boolean", bool),
}


class InvalidFMUState(ValueError):
    """The FMU returned invalid runtime kinematics."""


FMU_RUNTIME_ERRORS = (FMICallException, InvalidFMUState)


class FMUWrapper:
    """Manage one FMI 2.0 Co-Simulation instance and its communication time."""

    def __init__(self, fmu_file, *, initial_parameters=None, inputs=None):
        self._fmu_file = str(fmu_file)
        self._description = read_model_description(self._fmu_file)
        if self._description.fmiVersion != "2.0" or self._description.coSimulation is None:
            raise ValueError("Expected an FMI 2.0 Co-Simulation FMU")
        self._variables = {v.name: v for v in self._description.modelVariables}
        self._output_access = {}
        self._input_access = {}
        self._inputs = inputs
        self._directory = None
        self._fmu = None
        self._initialized = False
        self._time = None
        self._initial_parameters = dict(initial_parameters or {})

    def initialize(self, start_time, stop_time, *, parameters=None, input_overrides=None):
        if self._directory is not None:
            raise RuntimeError("Close the FMU before initializing it again")

        parameters = self._initial_parameters if parameters is None else parameters
        for spec in self._inputs or ():
            variable, suffix, convert = self._variable_access(spec.name)
            if variable.causality != "input":
                raise ValueError(f"FMU variable is not an input: {spec.name}")
            if variable.type != spec.type:
                raise ValueError(f"FMU input {spec.name} expects {variable.type}, configured as {spec.type}")
            self._input_access[spec.name] = (variable.valueReference, suffix, convert)

        self._directory = TemporaryDirectory(prefix="vehicle-fmu-")
        try:
            extract(self._fmu_file, unzipdir=self._directory.name)
            fmu = FMU2Slave(
                guid=self._description.guid,
                unzipDirectory=self._directory.name,
                modelIdentifier=self._description.coSimulation.modelIdentifier,
                instanceName="instance1",
            )
            fmu.instantiate()
            self._fmu = fmu
            fmu.setupExperiment(startTime=start_time, stopTime=stop_time)
            self._set_initial_parameters(parameters)
            fmu.enterInitializationMode()
            self._write_inputs({**{spec.name: spec.default for spec in self._inputs or ()},
                                **(input_overrides or {})})
            fmu.exitInitializationMode()
            self._time = start_time
            self._initialized = True
        except BaseException as error:
            try:
                self.close()
            except Exception as cleanup_error:
                error.add_note(f"FMU cleanup also failed: {cleanup_error}")
            if parameters and isinstance(error, Exception):
                raise RuntimeError(f"FMU initialization with configured parameters failed: {error}") from error
            raise

    def reinitialize(self, start_time, stop_time, parameters, inputs, *, recovering=False):
        """Replace the instance at the current communication point."""
        self.close(terminate=not recovering)
        self.initialize(start_time, stop_time, parameters=parameters, input_overrides=inputs)

    def _set_initial_parameters(self, parameters):
        groups = {}
        for name, value in parameters.items():
            variable, suffix, convert = self._variable_access(name)
            if not self.has_initial_parameter(name):
                raise ValueError(f"FMU variable is not a writable initialization parameter: {name}")
            valid_type = type(value) is convert or (convert is float and type(value) is int)
            if not valid_type or (convert is float and not isfinite(value)):
                raise ValueError(f"FMU initialization parameter {name} requires a valid {variable.type} value")
            references, values = groups.setdefault(suffix, ([], []))
            references.append(variable.valueReference)
            values.append(convert(value))
        for suffix, (references, values) in groups.items():
            getattr(self._fmu, f"set{suffix}")(references, values)

    def _require_initialized(self):
        if not self._initialized:
            raise RuntimeError("Initialize the FMU before using it")

    def _variable_access(self, name):
        variable = self._variables.get(name)
        if variable is None:
            raise ValueError(f"FMU variable not found: {name}")
        if variable.type not in _FMI_TYPES:
            raise TypeError(f"Unsupported FMI type for {name}: {variable.type}")
        suffix, convert = _FMI_TYPES[variable.type]
        return variable, suffix, convert

    def set_inputs(self, inputs):
        """Write a dictionary of input names and values, grouped by FMI type."""
        self._require_initialized()
        self._write_inputs(inputs)

    def _write_inputs(self, inputs):
        groups = {}
        for name, value in inputs.items():
            if name not in self._input_access:
                variable, suffix, convert = self._variable_access(name)
                if variable.causality != "input":
                    raise ValueError(f"FMU variable is not an input: {name}")
                self._input_access[name] = (variable.valueReference, suffix, convert)
            reference, suffix, convert = self._input_access[name]
            references, values = groups.setdefault(suffix, ([], []))
            references.append(reference)
            values.append(convert(value))
        for suffix, (references, values) in groups.items():
            getattr(self._fmu, f"set{suffix}")(references, values)

    def has_variable(self, name):
        return name in self._variables

    def has_initial_parameter(self, name):
        variable = self._variables.get(name)
        return (variable is not None and variable.causality == "parameter"
                and variable.variability in ("fixed", "tunable")
                and variable.initial in (None, "exact", "approx"))

    def configure_inputs(self, inputs):
        """Set typed defaults after inspecting the FMU description, before initialization."""
        if self._directory is not None:
            raise RuntimeError("Cannot configure inputs while the FMU is running")
        self._inputs = inputs

    def has_input(self, name, expected_type=None):
        variable = self._variables.get(name)
        return (variable is not None and variable.causality == "input"
                and (expected_type is None or variable.type == expected_type))

    @property
    def time(self):
        """Current communication time in seconds, or None while inactive."""
        return self._time

    def step(self, dt):
        """Advance by dt seconds and return the doStep turnaround time in ms."""
        self._require_initialized()
        if not isfinite(dt) or dt <= 0:
            raise ValueError("Step size must be finite and positive")
        started = perf_counter()
        self._fmu.doStep(currentCommunicationPoint=self._time, communicationStepSize=dt)
        elapsed_ms = (perf_counter() - started) * 1e3
        self._time += dt
        return elapsed_ms

    def get_output(self, variable_name):
        """Read a named FMU signal, including readable internal signals."""
        return self.get_outputs((variable_name,))[variable_name]

    def get_outputs(self, variable_names):
        """Return named signals in request order, using one read per FMI getter."""
        self._require_initialized()
        outputs = dict.fromkeys(variable_names)
        groups = {}
        for name in outputs:
            if name not in self._output_access:
                self.prepare_outputs((name,))
            reference, suffix, convert = self._output_access[name]
            names, references = groups.setdefault((suffix, convert), ([], []))
            names.append(name)
            references.append(reference)

        for (suffix, convert), (names, references) in groups.items():
            values = getattr(self._fmu, f"get{suffix}")(references)
            for name, value in zip(names, values, strict=True):
                outputs[name] = convert(value)
        return outputs

    def prepare_outputs(self, variable_names):
        """Resolve named output metadata before instantiating the FMU."""
        for name in variable_names:
            variable, suffix, convert = self._variable_access(name)
            self._output_access[name] = (variable.valueReference, suffix, convert)

    def close(self, *, terminate=True):
        """Release the instance and remove its extraction directory."""
        fmu, self._fmu = self._fmu, None
        directory, self._directory = self._directory, None
        initialized, self._initialized = self._initialized, False
        self._time = None
        try:
            if fmu is not None:
                try:
                    if initialized and terminate:
                        fmu.terminate()
                finally:
                    fmu.freeInstance()
        finally:
            if directory is not None:
                directory.cleanup()
