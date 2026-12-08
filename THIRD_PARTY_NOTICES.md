# Third-Party Notices

Casting Toolbox's own source code is MIT-licensed (see `LICENSE`). This file
records the third-party components that are actually distributed with the STEP/
STP import feature and their license terms. It is a provenance record, not a
legal opinion or a substitute for a legal review. A readable in-app copy is
available as `third-party-notices.html`.

## occt-wasm 5.24.1

- Upstream: https://github.com/andymai/occt-wasm
- Release tag: `v5.24.1` (`12d2e808c2465d3b39cdee1f8f49774cc8c0f0e3`)
- OCCT source commit: `a9620f61e167ebaef90a15d61d25ebe00a6a8720`
- Distribution location: `vendor/occt-wasm/`
- License expression: `(MIT OR Apache-2.0) AND LGPL-2.1-only WITH OCCT-exception-1.0`
- Upstream README distinguishes the TypeScript wrapper/build tooling
  (`MIT OR Apache-2.0`) from the compiled WASM output
  (`LGPL-2.1-only WITH OCCT-exception-1.0`).

The following files are shipped unmodified from the upstream npm package:

- Runtime files: `index.js`, `types.js`, `xcaf-document.js`, `svg.js`, `png.js`,
  `views.js`, `font5x7.js`, `occt-wasm.js`, `occt-wasm.wasm`
- License/provenance files: `LICENSE-MIT`, `LICENSE-APACHE`,
  `LICENSE_LGPL_21.txt`, `OCCT_LGPL_EXCEPTION.txt`, `LICENSE_RAPIDJSON.txt`,
  `SOURCE.txt`

`vendor/occt-wasm/NOTICE.md` contains the local provenance note. The upstream
source tag and commit, plus the OCCT build instructions, are recorded in
`vendor/occt-wasm/SOURCE.txt`.

### Open CASCADE Technology (OCCT)

The compiled WASM contains Open CASCADE Technology. It is distributed under
LGPL-2.1-only WITH the OCCT exception. The corresponding license and exception
texts are in `vendor/occt-wasm/LICENSE_LGPL_21.txt` and
`vendor/occt-wasm/OCCT_LGPL_EXCEPTION.txt`.

### RapidJSON

RapidJSON 1.1.0 is included in the OCCT/WASM build and is distributed under the
MIT License. The text is in `vendor/occt-wasm/LICENSE_RAPIDJSON.txt`.

## Source availability

The exact upstream source is identified by the tag and commit above. The
upstream build instructions are in `vendor/occt-wasm/SOURCE.txt`. This file does
not itself constitute a written offer or a statement that the current
distribution satisfies every source-provision obligation; the product maintainer
must confirm the distribution method with legal counsel before a public release.

## Existing non-STEP components

The product also contains existing rendering dependencies such as
`vendor/three.module.js`, `vendor/controls/OrbitControls.js` and
`vendor/mesh-bvh.module.js`. They are outside the STEP import change and were not
re-audited in this notice; their upstream terms remain applicable.
