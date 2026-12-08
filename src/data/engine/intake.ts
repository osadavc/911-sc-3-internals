// US K-Jetronic induction and fuel system. All offsets are in the ENGINE frame.
import layout from '../../generated/layout.json';
import type { Instance, ModuleData, Part, Step, Vec3 } from './types';

const part = (
  id: string, name: string, material: string, summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group: 'intake', motion: 'static', material, summary, detail, facts });

const parts: Part[] = [
  // air side
  part('air-filter-lid', 'Air cleaner cover', 'Moulded plastic', 'Closes the air filter and carries the intake horn.',
    'Fresh air enters through the horn and passes down through the filter. Spring clips and a strap hold the cover on.'),
  part('lid-strap', 'Cover strap', 'Painted steel', 'Holds the air cleaner cover down.',
    'A strap over the roof of the cover, hooked to the air box on both sides.'),
  part('air-filter', 'Air filter element', 'Pleated paper', 'A flat panel filter for all the air the engine breathes.',
    'The pleats pack a large filtering area into a shallow box. A rubber rim seals it between the air box and the cover.'),
  part('airflow-sensor', 'Air-flow sensor', 'Cast aluminium', 'Weighs the incoming air by how far it lifts a plate.',
    'All the air rises through this funnel before it reaches the throttle. The casting also carries the fuel distributor, so air measurement and fuel metering are one unit.'),
  part('sensor-plate', 'Sensor plate and lever', 'Aluminium', 'The round flap the air stream lifts.',
    'More air lifts it further up the cone. Its lever pushes the control plunger in the fuel distributor, with no electronics in between.'),
  part('intake-boot', 'Intake boot', 'Rubber', 'The big ribbed duct from the air-flow sensor to the throttle.',
    'It lets the two units move a little against each other. A split here lets in air the sensor never measured, and the engine runs lean.'),
  part('boot-clamp', 'Boot clamp', 'Stainless steel', 'Seals one end of the intake boot.', 'A worm-drive hose clamp.'),
  part('throttle-body', 'Throttle body', 'Cast aluminium', 'One butterfly valve controls the air for all six cylinders.',
    'The accelerator pedal turns the plate through a rod linkage. A switch on the spindle reports when it is closed or wide open.'),
  part('throttle-linkage', 'Throttle linkage', 'Steel', 'Turns the pull of the pedal into movement of the throttle.',
    'A bell crank on a small bracket with ball-jointed rods on both sides.'),
  part('airbox', 'Air box', 'Moulded plastic', 'Holds the filter on top and feeds the six runners below.',
    'The lower half is the plenum: air from the throttle collects here and each runner draws from it. A backfire can split these plastic boxes, a well-known weakness of this system.'),
  part('runner-coupler', 'Runner sleeve', 'Rubber', 'Flexible joint between a runner and the air box.',
    'It takes up heat expansion and vibration. Hardened or cracked sleeves are a common source of air leaks.'),
  part('coupler-clamp', 'Runner sleeve clamp', 'Stainless steel', 'Clamps a runner sleeve.', 'Two per sleeve: one on the air box, one on the runner.'),
  part('intake-runner', 'Intake runner', 'Cast aluminium', 'Carries air from the air box down to one intake port.',
    'Each bends to suit its place, because the air box is much shorter than the row of cylinders. The injector sits in a boss near the head, aimed down the port.'),
  part('intake-gasket', 'Intake gasket', 'Gasket', 'Seals a runner to its cylinder head.', 'It fits over the two manifold studs.'),
  part('runner-nut', 'Runner nut and washer', 'Steel', 'Holds a runner flange on its stud.', 'Two per cylinder.'),
  // fuel side
  part('fuel-distributor', 'Fuel distributor', 'Cast iron and aluminium', 'Meters fuel to the six injectors.',
    'The control plunger inside uncovers a narrow slit for each cylinder, further as the sensor plate rises. Valves behind a thin steel diaphragm keep the pressure drop across every slit the same, so the six get equal shares.',
    [['System', 'Bosch K-Jetronic (CIS)'], ['Outlets', '6']]),
  part('injector', 'Fuel injector', 'Brass and steel', 'Sprays fuel into the port, all the time the engine runs.',
    'It is not electrically fired or timed: it opens on fuel pressure and sprays continuously. A rubber ring and an insulating sleeve seat it in the runner.'),
  part('injector-line', 'Injector line', 'Steel', 'Feeds one injector from the fuel distributor.',
    'Six preformed steel pipes, each bent to its own route.'),
  part('fuel-supply-line', 'Fuel supply line', 'Steel', 'Brings filtered fuel to the distributor.',
    'It arrives under pressure from the electric pump and filter in the car.'),
  part('fuel-return-line', 'Fuel return line', 'Steel', 'Takes surplus fuel back to the tank.',
    'The pump delivers far more than the engine burns; the pressure regulator in the distributor sends the rest back.'),
  part('control-line', 'Control pressure line', 'Steel', 'Links the distributor to the warm-up regulator.',
    'The pressure in it pushes back on the control plunger. Less control pressure means the plate rises further and more fuel flows.'),
  part('wur-return-line', 'Regulator return line', 'Steel', 'Returns fuel bled off by the warm-up regulator.', 'It runs back to the fuel distributor.'),
  part('cold-start-line', 'Cold-start line', 'Steel', 'Feeds the cold-start valve.', 'It takes fuel at full system pressure from the distributor.'),
  part('frequency-line', 'Frequency valve line', 'Steel', 'Connects the frequency valve into the fuel circuit.',
    'One end goes to the distributor, the other to the fuel return.'),
  part('line-clip', 'Line clip', 'Plastic', 'Keeps neighbouring fuel lines apart.', 'It stops them chafing against each other as the engine vibrates.'),
  part('frequency-valve', 'Frequency valve', 'Steel', 'Trims the mixture on US cars, using the oxygen sensor.',
    'The lambda control unit switches it on and off many times a second. Changing the on time shifts a pressure inside the distributor, enriching or leaning all six cylinders so the catalytic converter can work.'),
  part('warmup-regulator', 'Warm-up regulator', 'Cast aluminium', 'Enriches the mixture while the engine is cold.',
    'A heated bimetal strip lowers the control pressure when cold. As it warms, pressure rises and the mixture leans to normal.'),
  part('cold-start-valve', 'Cold-start valve', 'Steel and brass', 'An extra injector used only for cold starts.',
    'A solenoid sprays into the air box while the starter turns. A temperature-sensitive time switch limits how long, so the engine does not flood.'),
  // idle and overrun air
  part('aux-air-valve', 'Auxiliary air valve', 'Plated steel', 'Gives a fast idle while the engine is cold.',
    'It lets extra air past the closed throttle. An electric heater slowly closes it as the engine warms; the air has already been measured, so fuel follows.'),
  part('decel-valve', 'Deceleration valve', 'Aluminium', 'Lets some air past the throttle when you lift off.',
    'High vacuum on the overrun opens its diaphragm. The extra air helps the fuel burn cleanly instead of leaving the engine unburnt.'),
  part('aux-air-hose', 'Auxiliary air hose', 'Rubber', 'Carries air around the throttle through the auxiliary valve.',
    'One hose runs from the boot to the valve, the other from the valve into the air box.'),
  part('decel-hose', 'Deceleration valve hose', 'Rubber', 'Carries air around the throttle through the deceleration valve.',
    'One hose joins the boot, the other the air box.'),
  part('vacuum-hose', 'Vacuum hose', 'Rubber', 'A small signal hose from the throttle body.', 'In this model it runs to the warm-up regulator.'),
  part('booster-hose', 'Brake servo hose', 'Rubber', 'Takes vacuum from the plenum to the brake servo.',
    'It continues forward through the car; only its engine end is shown.'),
];

const instances: Instance[] = [];
const NAME = new Map(parts.map((p) => [p.id, p.name]));
interface Extra { label?: string; via?: Vec3; carriedBy?: string; fixed?: boolean }
const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Extra = {}) => {
  instances.push({ id, partId, offset, blockedBy, ...extra });
};

const CYLS = [1, 2, 3, 4, 5, 6] as const;
const INJ_LINES = CYLS.map((n) => `injector-line_c${n}`);
const side = (n: number) => (layout.CYLINDERS[String(n) as keyof typeof layout.CYLINDERS].bank === 'L' ? -1 : 1);

// air cleaner
inst('lid-strap', 'lid-strap', [-90, 575, 0]);
inst('air-filter-lid', 'air-filter-lid', [-90, 500, 0], ['lid-strap']);
inst('air-filter', 'air-filter', [-60, 420, 0], ['air-filter-lid']);

// boot and air hoses
inst('boot-clamp_sensor', 'boot-clamp', [40, 478, -40], [], { label: 'Boot clamp (sensor end)' });
inst('boot-clamp_throttle', 'boot-clamp', [0, 462, -95], [], { label: 'Boot clamp (throttle end)' });
inst('intake-boot', 'intake-boot', [30, 540, -50],
  ['boot-clamp_sensor', 'boot-clamp_throttle', 'aux-air-hose_a', 'decel-hose_a'], { via: [0, 60, 0] });
inst('aux-air-hose_a', 'aux-air-hose', [-60, 470, -190], [], { label: 'Auxiliary air hose (from boot)' });
inst('aux-air-hose_b', 'aux-air-hose', [-40, 320, -105], [], { label: 'Auxiliary air hose (to air box)' });
inst('decel-hose_a', 'decel-hose', [130, 470, -150], [], { label: 'Deceleration valve hose (from boot)' });
inst('decel-hose_b', 'decel-hose', [100, 310, -200], [], { label: 'Deceleration valve hose (to air box)' });
inst('vacuum-hose', 'vacuum-hose', [-130, 390, -170]);
inst('booster-hose', 'booster-hose', [0, 330, -190]);

// fuel lines
inst('line-clip_L', 'line-clip', [-130, 520, 40], [], { label: 'Line clip (injector lines)' });
inst('line-clip_R', 'line-clip', [0, 520, -150], [], { label: 'Line clip (regulator lines)' });
CYLS.forEach((n) => {
  const s = side(n);
  inst(`injector-line_c${n}`, 'injector-line', [s * 130, 480, 0], s < 0 ? ['line-clip_L'] : [], {
    label: `Injector line (cylinder ${n})`,
    // the left-bank lines slide out from under the filter tray before lifting
    via: s < 0 ? [0, 0, 30] : [0, 40, 0],
  });
});
inst('fuel-line_supply', 'fuel-supply-line', [190, 420, -80]);
inst('fuel-line_return', 'fuel-return-line', [150, 450, -110]);
inst('fuel-line_control', 'control-line', [-30, 440, -150], ['line-clip_R']);
inst('fuel-line_wur-return', 'wur-return-line', [-30, 410, -200], ['line-clip_R']);
inst('fuel-line_cold-start', 'cold-start-line', [30, 360, -240]);
inst('fuel-line_freq-a', 'frequency-line', [220, 430, -50], [], { label: 'Frequency valve line (distributor)' });
inst('fuel-line_freq-b', 'frequency-line', [215, 400, -160], [], { label: 'Frequency valve line (return)' });

// mixture control unit
inst('fuel-distributor', 'fuel-distributor', [130, 480, 0],
  [...INJ_LINES, 'fuel-line_supply', 'fuel-line_return', 'fuel-line_control', 'fuel-line_wur-return',
    'fuel-line_cold-start', 'fuel-line_freq-a'], { via: [0, 50, 0] });
inst('frequency-valve', 'frequency-valve', [190, 390, -110], ['fuel-line_freq-a', 'fuel-line_freq-b']);
inst('airflow-sensor', 'airflow-sensor', [60, 410, 0], ['fuel-distributor', 'frequency-valve', 'intake-boot'], { via: [0, 50, 0] });
inst('sensor-plate', 'sensor-plate', [0, -40, 0], [], { carriedBy: 'airflow-sensor', fixed: true });

// throttle and cold-running parts
inst('throttle-linkage', 'throttle-linkage', [110, 410, -200]);
inst('throttle-body', 'throttle-body', [0, 400, -100], ['intake-boot', 'throttle-linkage', 'vacuum-hose'], { via: [0, 45, 0] });
inst('cold-start-valve', 'cold-start-valve', [0, 330, -140], ['fuel-line_cold-start'], { via: [0, 0, -50] });
inst('warmup-regulator', 'warmup-regulator', [-120, 300, -150], ['fuel-line_control', 'fuel-line_wur-return', 'vacuum-hose'], { via: [0, 0, -50] });
inst('aux-air-valve', 'aux-air-valve', [-50, 300, -190], ['aux-air-hose_a', 'aux-air-hose_b'], { via: [0, 0, -45] });
inst('decel-valve', 'decel-valve', [140, 300, -130], ['decel-hose_a', 'decel-hose_b'], { via: [30, 0, -20] });

// per cylinder
CYLS.forEach((n) => {
  const s = side(n);
  const my = (name: string) => `${name} (cylinder ${n})`;
  // injectors pull straight out of their bosses, about 28 degrees from vertical
  inst(`injector_c${n}`, 'injector', [s * 215, 310, 0], [`injector-line_c${n}`], { label: my(NAME.get('injector')!), via: [s * 28, 53, 0] });
  for (const k of ['a', 'b']) {
    inst(`runner-nut_c${n}-${k}`, 'runner-nut', [s * 205, 255, 0], [], { label: my(NAME.get('runner-nut')!), via: [0, 30, 0] });
  }
  inst(`coupler-clamp_c${n}-a`, 'coupler-clamp', [s * 100, 330, 0], [], { label: my('Sleeve clamp, runner end') });
  inst(`coupler-clamp_c${n}-b`, 'coupler-clamp', [s * 42, 330, 0], [], { label: my('Sleeve clamp, air box end') });
  inst(`runner_c${n}`, 'intake-runner', [s * 150, 230, 0], [
    `runner-nut_c${n}-a`, `runner-nut_c${n}-b`, `coupler-clamp_c${n}-a`, `injector-line_c${n}`,
    // the middle and flywheel-end right runners pass under the sensor casting and its valve
    ...(n === 5 ? ['airflow-sensor'] : []), ...(n === 6 ? ['frequency-valve'] : []),
  ], { label: my(NAME.get('intake-runner')!), via: [0, 18, 0] });
  inst(`intake-gasket_c${n}`, 'intake-gasket', [s * 150, 170, 0], [`runner_c${n}`], { label: my(NAME.get('intake-gasket')!), via: [0, 30, 0] });
  inst(`runner-coupler_c${n}`, 'runner-coupler', [s * 72, 330, 0], [`runner_c${n}`, `coupler-clamp_c${n}-b`], { label: my(NAME.get('runner-coupler')!) });
});

inst('airbox', 'airbox', [0, 330, 0], [
  ...CYLS.map((n) => `runner-coupler_c${n}`), 'air-filter', 'airflow-sensor', 'throttle-body', 'cold-start-valve',
  'warmup-regulator', 'aux-air-valve', 'decel-valve', 'booster-hose',
]);

const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });
const each = (stems: string[]) => stems.flatMap((s) => CYLS.map((n) => `${s}_c${n}`));

step('air-cleaner', 300, 'Air cleaner', 'Unhook the strap and clips, lift off the cover and take out the filter element.',
  ['lid-strap', 'air-filter-lid', 'air-filter']);
step('intake-boot', 310, 'Intake boot and air hoses', 'Slacken the clamps and pull off the big boot, then the small air and vacuum hoses.',
  ['boot-clamp_sensor', 'boot-clamp_throttle', 'aux-air-hose_a', 'decel-hose_a', 'intake-boot', 'aux-air-hose_b', 'decel-hose_b', 'vacuum-hose', 'booster-hose']);
step('fuel-lines', 320, 'Fuel lines', 'With the pressure released, undo the unions and lift the steel lines off as they are: do not bend them.',
  ['line-clip_L', 'line-clip_R', ...INJ_LINES, 'fuel-line_supply', 'fuel-line_return', 'fuel-line_control', 'fuel-line_wur-return', 'fuel-line_cold-start', 'fuel-line_freq-a', 'fuel-line_freq-b']);
step('mixture-unit', 330, 'Mixture control unit', 'Lift off the fuel distributor and the frequency valve, then the air-flow sensor casting beneath them.',
  ['fuel-distributor', 'frequency-valve', 'airflow-sensor']);
step('throttle-and-valves', 340, 'Throttle and cold-running parts', 'Disconnect the linkage, then unbolt the throttle body and the valves around the back of the air box.',
  ['throttle-linkage', 'throttle-body', 'cold-start-valve', 'warmup-regulator', 'aux-air-valve', 'decel-valve']);
step('injectors', 350, 'Injectors', 'Pull each injector straight out of its boss. The sealing rings are renewed on the way back.',
  each(['injector']));
step('runners', 360, 'Intake runners', 'Undo the two nuts on each flange, slacken the clamps, and draw each runner off its studs and out of its sleeve.',
  [...CYLS.flatMap((n) => [`runner-nut_c${n}-a`, `runner-nut_c${n}-b`]), ...CYLS.map((n) => `coupler-clamp_c${n}-a`), ...each(['runner', 'intake-gasket'])]);
step('air-box', 370, 'Air box', 'Slide off the six sleeves and lift the air box away. The tops of the cylinders are now open to view.',
  [...CYLS.map((n) => `coupler-clamp_c${n}-b`), ...each(['runner-coupler']), 'airbox']);

export const data: ModuleData = { parts, instances, steps };
