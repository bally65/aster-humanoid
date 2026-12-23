// SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
// SPDX-License-Identifier: MIT
import fs from 'node:fs'
import path from 'node:path'
import validator from 'gltf-validator'
if (process.argv.length < 3) throw new Error('Pass one or more model directories')
for (const dir of process.argv.slice(2)) {
  const bytes = fs.readFileSync(path.join(dir,'model.glb'))
  const manifest = JSON.parse(fs.readFileSync(path.join(dir,'assembly.json')))
  const header = JSON.parse(bytes.toString('utf8',20,20+bytes.readUInt32LE(12)))
  const ids = new Set(header.nodes.map(n=>n.name))
  if (ids.size !== manifest.solids || header.nodes.length !== manifest.solids ||
     header.nodes.some(n=>n.mesh===undefined)||header.buffers.some(b=>b.uri)||header.images?.length)
      throw new Error('Lost, duplicated or external objects in '+dir)
  const report=await validator.validateBytes(new Uint8Array(bytes),{maxIssues:30})
  const {numErrors,numWarnings,messages}=report.issues
  console.log(manifest.model,ids.size,'instances',numErrors,'errors',numWarnings,'warnings')
  if(numErrors||numWarnings) {console.log(messages.slice(0,4));process.exitCode=1}
}
