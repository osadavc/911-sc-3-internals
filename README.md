# 1983 Porsche 911 SC

![A red 911 SC with the rear bodywork cut away to show the engine and suspension](docs/911-sc.webp)

You can take this 911 apart in your browser. The [3.0-litre engine](docs/engine.webp) alone has [989 pieces](docs/flat-lay.webp), including the nine bolts that hold the flywheel to the crankshaft.

## Run locally

```sh
bun install
bun run dev
```

Open [localhost:5191](http://localhost:5191). Press `I` to inspect the engine, then `Space` to watch it run in cutaway.

<details>
<summary>Rebuild the models</summary>

The models are in [`public/models`](public/models). You only need [uv](https://docs.astral.sh/uv/) if you change the [CAD](cad).

```sh
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv -r cad/requirements.txt

# engine
bun run engine

# car
cad/.venv/bin/python cad/car/build.py && bun cad/car/pack.ts
```

</details>

This unofficial model pairs a European body with a US-spec engine. Dimensions are approximate.
