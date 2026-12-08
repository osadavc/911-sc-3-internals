# Flat Six

A 1983 911 SC 3.0 in your browser. Look through the car. Take the engine apart.

![The painted car](docs/car.webp)

## The car

See it in glass or paint. Open the lid. Lower the engine out. Run it.

![The car with a glass body](docs/glass.webp)

## The engine

989 pieces in nine segments. Pull a segment out. X-ray it, cut it open or run it.

![The engine](docs/engine.webp)

Or lay every piece flat.

![Every engine piece laid flat](docs/flat-lay.webp)

## Run it

You need [Bun](https://bun.sh).

```bash
bun install
bun run dev
```

Then open http://localhost:5191.

## Rebuild the models

The models are already in `public/models`. Rebuild them only after changing the CAD. You need [uv](https://docs.astral.sh/uv/).

```bash
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv -r cad/requirements.txt

# engine
bun run engine

# car
cad/.venv/bin/python cad/car/build.py && bun cad/car/pack.ts
```

## Built with

build123d for the engine. Python for the car. React and three.js for the app.

## Accuracy

The shapes are approximate. Don't use them for workshop work. The body is the European car. The engine is the US one.

This is an unofficial study. It is not affiliated with Porsche.
