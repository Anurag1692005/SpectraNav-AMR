const express = require('express');
const http = require('http');
const path = require('path');
const fs = require('fs');

const app = express();
const PORT = process.env.PORT || 3000;

app.use(express.json({ limit: '10mb' }));
app.use(express.static(path.join(__dirname, 'public')));

// API endpoint to save maps directly to Windows filesystem
app.post('/api/save-map', (req, res) => {
    const { mapName, mapData, metadata } = req.body;
    const mapsDir = path.join(__dirname, 'maps');
    
    if (!fs.existsSync(mapsDir)) {
        fs.mkdirSync(mapsDir, { recursive: true });
    }
    
    const yamlPath = path.join(mapsDir, `${mapName}.yaml`);
    const jsonPath = path.join(mapsDir, `${mapName}.json`);
    
    const yamlContent = `image: ${mapName}.pgm
resolution: ${metadata.resolution || 0.05}
origin: [${metadata.originX || 0.0}, ${metadata.originY || 0.0}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25`;

    try {
        fs.writeFileSync(yamlPath, yamlContent);
        fs.writeFileSync(jsonPath, JSON.stringify(mapData, null, 2));
        console.log(`[MAP SAVER] Saved map to ${yamlPath}`);
        res.json({ success: true, message: `Map saved successfully as ${mapName}.yaml`, path: yamlPath });
    } catch (err) {
        console.error('[MAP SAVER ERROR]', err);
        res.status(500).json({ success: false, error: err.message });
    }
});

app.get('/api/status', (req, res) => {
    res.json({ status: 'running', stack: 'rbot ROS2/Nav2/SLAM Windows Simulator', node: process.version });
});

app.listen(PORT, () => {
    console.log(`=======================================================`);
    console.log(`  ROBOLABS AI (rlxai) - rbot AMR Simulator on Windows  `);
    console.log(`  Server running at: http://localhost:${PORT}          `);
    console.log(`=======================================================`);
});
