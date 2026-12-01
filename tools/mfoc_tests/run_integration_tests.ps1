$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$core = Join-Path $repo 'mfoc/tests/scripts/run_core_tests.ps1'
$fixtures = Join-Path $repo 'tools/mfoc_tests'
$libraryTests = Join-Path $repo 'mfoc/tests'
$busArgs = @("-I$repo/peripheral/mfoc", '-DMFOC_PERFC_HZ=170000000U')
& $core -Tests board_bus -FixtureRoot $fixtures -FixtureGroup core `
    -ExtraArguments $busArgs
& $core -Tests board_bus -FixtureRoot $fixtures -FixtureGroup core `
    -ExtraArguments $busArgs `
    -ControlHz 16000
$irqArgs = @('-DMFOC_ISR_MEASURE=0', "-I$fixtures/irq_binding",
    "-I$libraryTests/motor", "-I$repo/target/stm32g431", "-I$repo/peripheral/mfoc",
    "$repo/peripheral/mfoc/mfoc_motor_irq.c")
& $core -Tests motor_irq -FixtureRoot $fixtures -ExtraArguments $irqArgs
& (Join-Path $libraryTests 'scripts/run_abi_tests.ps1') `
    -PerfcInclude (Join-Path $repo 'modus/lib/perf_counter')
foreach ($script in @('run_port_tests.ps1', 'run_at32f413_port_tests.ps1',
                      'run_app_tests.ps1', 'run_debug_tests.ps1')) {
    & (Join-Path $PSScriptRoot "scripts/$script")
}
