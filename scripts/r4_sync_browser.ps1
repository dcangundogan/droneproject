param(
    [Parameter(Mandatory = $true)]
    [string]$ViewerDir
)

$ErrorActionPreference = 'Stop'
$viewer = (Resolve-Path -LiteralPath $ViewerDir).Path
$assetRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\assets')).Path
$viewerUri = [Uri]::new($viewer.TrimEnd('\') + '\')
$assetUri = [Uri]::new($assetRoot)
$relativeAssetRoot = [Uri]::UnescapeDataString(
    $viewerUri.MakeRelativeUri($assetUri).ToString()
)

function Replace-Exact([string]$Path, [string]$Old, [string]$New) {
    $content = [IO.File]::ReadAllText($Path).Replace("`r`n", "`n")
    if ($content.Contains($New)) { return }
    if (-not $content.Contains($Old)) {
        throw "Expected text not found in $Path`: $Old"
    }
    [IO.File]::WriteAllText($Path, $content.Replace($Old, $New))
}

$vite = Join-Path $viewer 'vite.config.ts'
Replace-Exact $vite "export default defineConfig({`n  plugins: [react()]," `
    "export default defineConfig({`n  plugins: [react()],`n  // R4: serve the native repository's assets directly. No copied world data.`n  publicDir: '$relativeAssetRoot',"
$vitePublic = "  // R4: serve the native repository's assets directly. No copied world data.`n  publicDir: '$relativeAssetRoot',"
$viteContent = [IO.File]::ReadAllText($vite).Replace("`r`n", "`n")
[IO.File]::WriteAllText($vite, $viteContent.Replace(
    "$vitePublic`n$vitePublic", $vitePublic
))

$droneLoader = Join-Path $viewer 'src\data\assets\droneLoader.ts'
Replace-Exact $droneLoader "const ASSETS_BASE = '/assets/drones/';" `
    "const ASSETS_BASE = '/drones/';"

$obstacleLoader = Join-Path $viewer 'src\data\assets\obstacleLoader.ts'
$oldObstacleBase = @'
const ASSETS_BASE = '/assets/obstacles/';
const MANIFEST_URL = `${ASSETS_BASE}manifest.json`;
'@
$newObstacleBase = @'
const ENVIRONMENT_ID = new URLSearchParams(window.location.search).get('environment') ?? 'default';
const ASSETS_BASE = `/environments/${ENVIRONMENT_ID}/`;
const MANIFEST_URL = `${ASSETS_BASE}pack.json`;
'@
Replace-Exact $obstacleLoader $oldObstacleBase $newObstacleBase
$obstacleContent = [IO.File]::ReadAllText($obstacleLoader).Replace("`r`n", "`n")
$obstacleContent = $obstacleContent.Replace(
    "    const pack = await res.json() as { obstacles?: unknown };`n    manifestRaw = pack.obstacles;",
    "    const packOrManifest = await res.json() as { obstacles?: unknown };`n    // Direct manifests remain accepted for focused loader tests and old packs.`n    manifestRaw = packOrManifest.obstacles ?? packOrManifest;"
)
[IO.File]::WriteAllText($obstacleLoader, $obstacleContent)
Replace-Exact $obstacleLoader `
    "    manifestRaw = await res.json();" `
    "    const packOrManifest = await res.json() as { obstacles?: unknown };`n    // Direct manifests remain accepted for focused loader tests and old packs.`n    manifestRaw = packOrManifest.obstacles ?? packOrManifest;"

$terrain = Join-Path $viewer 'src\scene\Terrain.tsx'
$oldTerrainEntry = @'
export function Terrain({ manifestUrl = '/assets/terrain/manifest.json' }: TerrainProps) {
'@
$newTerrainEntry = @'
const ENVIRONMENT_ID = new URLSearchParams(window.location.search).get('environment') ?? 'default';
const ENVIRONMENT_BASE = `/environments/${ENVIRONMENT_ID}/`;

export function Terrain({ manifestUrl = `${ENVIRONMENT_BASE}pack.json` }: TerrainProps) {
'@
Replace-Exact $terrain $oldTerrainEntry $newTerrainEntry
Replace-Exact $terrain `
    "      .then(async (m: TerrainManifest) => {" `
    "      .then(async (pack: { terrain: TerrainManifest }) => {`n        const m = pack.terrain;"
Replace-Exact $terrain `
    '          const res = await fetch(`/assets/terrain/${name}`, { method: ''HEAD'' });' `
    '          const res = await fetch(`${ENVIRONMENT_BASE}${name}`, { method: ''HEAD'' });'
Replace-Exact $terrain '/assets/terrain/${manifest.heightmap!}' `
    '${ENVIRONMENT_BASE}${manifest.heightmap!}'
Replace-Exact $terrain '/assets/terrain/${manifest.albedo!}' `
    '${ENVIRONMENT_BASE}${manifest.albedo!}'

$sceneRoot = Join-Path $viewer 'src\scene\SceneRoot.tsx'
$sceneContent = [IO.File]::ReadAllText($sceneRoot).Replace("`r`n", "`n")
$sceneContent = $sceneContent.Replace(
    "const ENVIRONMENT_ID = new URLSearchParams(window.location.search).get('environment') ?? 'default';`nconst ENVIRONMENT_BASE = ``/environments/`${ENVIRONMENT_ID}/```;`n`n",
    ''
)
$sceneContent = $sceneContent.Replace(
    'url={`${ENVIRONMENT_BASE}sky/sky.hdr`}',
    'url="/environments/default/sky/sky.hdr"'
)
$sceneContent = $sceneContent.Replace(
    'url="/assets/sky/sky.hdr"',
    'url="/environments/default/sky/sky.hdr"'
)
[IO.File]::WriteAllText($sceneRoot, $sceneContent)

$obstacleTests = Join-Path $viewer 'src\tests\assets\obstacleLoader.test.ts'
$testContent = [IO.File]::ReadAllText($obstacleTests).Replace("`r`n", "`n")
$testContent = $testContent.Replace(
    "url.endsWith('manifest.json')",
    "url.endsWith('pack.json')"
)
$testContent = $testContent.Replace(
    'json: () => Promise.resolve(manifest)',
    'json: () => Promise.resolve({ obstacles: manifest })'
)
[IO.File]::WriteAllText($obstacleTests, $testContent)

Write-Host "Browser viewer now reads environment packs from $assetRoot"
