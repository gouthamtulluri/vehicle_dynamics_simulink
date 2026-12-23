clear elems;
elems(1) = Simulink.BusElement;
elems(1).Name = 'delta_f';
elems(1).DataType = 'double';
elems(1).Dimensions = 1;

elems(2) = Simulink.BusElement;
elems(2).Name = 'v_x';
elems(2).DataType = 'double';
elems(2).Dimensions = 1;

DriverCmdBus = Simulink.Bus;
DriverCmdBus.Elements = elems;

clear elems;
elems(1) = Simulink.BusElement;
elems(1).Name = 'M_z';
elems(1).DataType = 'double';
elems(1).Dimensions = 1;

ActuatorBus = Simulink.Bus;
ActuatorBus.Elements = elems;

clear elems;
elems(1) = Simulink.BusElement;
elems(1).Name = 'v_y';
elems(1).DataType = 'double';
elems(1).Dimensions = 1;

elems(2) = Simulink.BusElement;
elems(2).Name = 'r';
elems(2).DataType = 'double';
elems(2).Dimensions = 1;

elems(3) = Simulink.BusElement;
elems(3).Name = 'psi';
elems(3).DataType = 'double';
elems(3).Dimensions = 1;

elems(4) = Simulink.BusElement;
elems(4).Name = 'X';
elems(4).DataType = 'double';
elems(4).Dimensions = 1;

elems(5) = Simulink.BusElement;
elems(5).Name = 'Y';
elems(5).DataType = 'double';
elems(5).Dimensions = 1;

elems(6) = Simulink.BusElement;
elems(6).Name = 'a_y';
elems(6).DataType = 'double';
elems(6).Dimensions = 1;

VehStateBus = Simulink.Bus;
VehStateBus.Elements = elems;
clear elems;