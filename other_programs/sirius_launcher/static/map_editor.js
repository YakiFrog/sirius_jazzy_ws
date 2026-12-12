'use strict';

(() => {
  const zoomStep = 1.18;
  const wheelZoomRate = Math.log(1.10) / 100;
  const zoomSensitivityKey = 'sirius-map-editor-zoom-sensitivity';
  const appearanceKey = 'sirius-map-editor-path-appearance';
  const viewPreferencesKey = 'sirius-map-editor-view-preferences';
  const appearanceDefaults = {
    pathWidth: 2.5, pathColor: '#169b62', linkColor: '#166bdb',
    waypointColor: '#075cb9', waypointRadius: 4, arrowSize: 100, showNumbers: true,
  };
  const appearance = {...appearanceDefaults};
  const layerNames = {map: 'PGM', semantic: 'Road Semantic', texture: 'Texture Image',
    costmap: 'Cost Map', inflation: 'Inflation (Nav2)', drawing: 'Drawing',
    path: 'Path', waypoints: 'Waypoints', landmarks: 'Landmarks'};
  const layerMarkup = Object.entries(layerNames).map(([key, name]) => `
    <div class="me-layer-row">
      <label><input type="checkbox" data-layer="${key}" checked> ${name}</label>
      <input type="range" min="0" max="100" step="1" value="100" data-opacity="${key}"
             aria-label="${name} opacity" aria-valuetext="100%">
      <output data-opacity-value="${key}">100%</output>
    </div>`).join('');
  const tools = {
    select: ['Select', '<path d="m4 3 6 17 2.5-6 6.5-2.5L4 3Z"/>'],
    pan: ['Pan', '<path d="M8 12V5a1.5 1.5 0 0 1 3 0v6-8a1.5 1.5 0 0 1 3 0v8-6a1.5 1.5 0 0 1 3 0v7-4a1.5 1.5 0 0 1 3 0v7a6 6 0 0 1-6 6h-2c-2 0-3-1-4-2l-4-5a1.5 1.5 0 0 1 2-2l2 2"/>'],
    pen: ['Pen', '<path d="m4 16-1 5 5-1L20 8l-4-4L4 16Zm10-10 4 4"/>'],
    eraser: ['Eraser', '<path d="m3 14 8-10a2 2 0 0 1 3 0l6 5a2 2 0 0 1 0 3l-7 8H8l-5-4a2 2 0 0 1 0-2Zm4-4 9 7m-3 3h8"/>'],
    cost: ['Cost Pen', '<path d="m4 16-1 5 5-1L20 8l-4-4L4 16Zm10-10 4 4"/><path d="M14 13h5m-2.5-2.5v5"/>'],
    'cost-eraser': ['Cost Eraser', '<path d="m3 14 8-10a2 2 0 0 1 3 0l6 5a2 2 0 0 1 0 3l-7 8H8l-5-4a2 2 0 0 1 0-2Zm4-4 9 7m-3 3h8"/><path d="M15 4 20 9"/>'],
    add: ['Waypoint', '<path d="M10 21s-6-5.4-6-11a6 6 0 0 1 12 0c0 5.6-6 11-6 11Z"/><circle cx="10" cy="10" r="2"/><path d="M16 16h5m-2-2 2 2-2 2"/>'],
    landmark: ['Landmark', '<path d="M5 21V4m0 1c6-5 8 4 14 0v9c-6 4-8-5-14 0"/>'],
  };
  const toolShortcuts = {select: 'V', pan: 'H', pen: 'P', eraser: 'E', cost: 'C', 'cost-eraser': 'X',
    add: 'W', landmark: 'L'};
  const toolMarkup = Object.entries(tools).map(([mode, [label, icon]]) => {
    const shortcut = toolShortcuts[mode];
    return `<button type="button" class="hbtn me-tool" id="me-${mode}" data-tool="${mode}" title="${label} (${shortcut})" aria-keyshortcuts="${shortcut}" aria-pressed="${mode === 'select'}"><kbd class="me-key" aria-hidden="true">${shortcut}</kbd><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${icon}</svg><span>${label}</span></button>`;
  }).join('');
  const sidebarIcons = {
    layers: '<path d="m12 3 9 5-9 5-9-5zm-9 9 9 5 9-5m-18 4 9 5 9-5"/>',
    costmap: '<rect x="3.5" y="3.5" width="17" height="17" rx="2"/><path d="M3.5 9.2h17m-17 5.6h17M9.2 3.5v17m5.6-17v17"/><circle cx="12" cy="12" r="1.1" fill="currentColor" stroke="none"/>',
    waypoint: '<path d="M12 21s-6.5-5.7-6.5-11.4a6.5 6.5 0 1 1 13 0C18.5 15.3 12 21 12 21Z"/><circle cx="12" cy="9.5" r="2"/>',
    landmark: tools.landmark[1],
    format: '<path d="M8 3H5v18h14V7l-4-4H8Zm7 0v5h4m-9 3-2 2 2 2m4-4 2 2-2 2"/>',
    chevron: '<path d="m9 6 6 6-6 6"/>',
    up: '<path d="M12 20V5m-6 6 6-6 6 6"/>',
    down: '<path d="M12 4v15m-6-6 6 6 6-6"/>',
    insert: tools.add[1],
    path: '<circle cx="5" cy="18" r="2"/><circle cx="19" cy="6" r="2"/><path d="M7 18h5a3 3 0 1 0 0-6 3 3 0 1 1 0-6h5"/>',
    open: '<path d="M3 19V6a2 2 0 0 1 2-2h4l2 3h8a2 2 0 0 1 2 2v1m0 0H7l-4 9h15z"/>',
    import: '<path d="M12 3v12m-4-4 4 4 4-4M4 15v5h16v-5"/>',
    export: '<path d="M12 15V3m-4 4 4-4 4 4M4 15v5h16v-5"/>',
    apply: '<path d="m5 12 4 4 10-10"/>',
    clear: '<path d="m6 6 12 12M18 6 6 18"/>',
    edit: tools.pen[1],
    trash: '<path d="M4 7h16M9 7V4h6v3m3 0-1 13H7L6 7m4 4v5m4-5v5"/>',
    reset: '<path d="M4 12a8 8 0 1 0 2-5.3L4 9m0-4v4h4"/>',
  };
  const sidebarIcon = name => `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${sidebarIcons[name]}</svg>`;
  const panelBadge = icon => `<span class="me-panel-icon">${sidebarIcon(icon)}</span>`;
  const sidebarAction = (icon, label) => `${sidebarIcon(icon)}<span>${label}</span>`;
  const sectionSummary = (icon, label, countId) => `<summary class="me-sidebar-summary">
    ${panelBadge(icon)}<span class="me-panel-label">${label}</span>
    ${countId ? `<span class="me-panel-count" id="${countId}">0</span>` : ''}
    <span class="me-summary-chevron">${sidebarIcon('chevron')}</span>
  </summary>`;
  const page = document.createElement('section');
  page.id = 'page-map-editor';
  page.className = 'page';
  page.setAttribute('aria-label', 'Map Editor');
  page.innerHTML = `
    <header class="me-header">
      <div class="me-title"><h1>Map Editor</h1><div class="me-context"><span id="me-map-label">No map</span><span id="me-semantic-label" hidden></span><span id="me-route-label">No waypoints</span></div></div>
      <div class="me-actions">
        <button type="button" class="hbtn me-recent-trigger" id="me-recent" aria-haspopup="dialog">${recentIcon('history')}<span>Recent</span></button>
        <button type="button" class="hbtn" id="me-open-map">Open Map</button>
        <button type="button" class="hbtn" id="me-open-route">Open Waypoints</button>
        <button type="button" class="hbtn" id="me-new-route">New Route</button>
        <button type="button" class="primary-button" id="me-export">Export</button>
      </div>
    </header>
    <p class="me-status" id="me-status" role="status"></p>
    <div class="me-layout">
      <section class="me-map-panel" id="me-map-panel" aria-label="Map canvas">
        <div class="me-tools" role="group" aria-label="Map tools">
          <div class="me-tool-group">${toolMarkup}</div>
          <div class="me-tool-group me-view-tools">
            <button type="button" class="hbtn" id="me-undo" aria-label="Undo" aria-keyshortcuts="Control+Z Meta+Z" title="Undo (Ctrl+Z)">↶</button>
            <button type="button" class="hbtn" id="me-redo" aria-label="Redo" aria-keyshortcuts="Control+Shift+Z Meta+Shift+Z" title="Redo (Ctrl+Shift+Z)">↷</button>
            <button type="button" class="hbtn" id="me-zoom-out" aria-label="Zoom out" aria-keyshortcuts="-" title="Zoom out (-)">−</button>
            <button type="button" class="hbtn" id="me-zoom-in" aria-label="Zoom in" aria-keyshortcuts="+" title="Zoom in (+)">+</button>
            <button type="button" class="hbtn" id="me-zoom-settings" aria-label="Zoom sensitivity"
                    aria-expanded="false" aria-controls="me-zoom-control" title="Zoom sensitivity">
              <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" aria-hidden="true"><path d="M4 7h16M4 17h16M9 4v6m6 4v6"/></svg>
            </button>
            <button type="button" class="hbtn" id="me-native" title="One screen pixel per PGM cell (0)" aria-keyshortcuts="0">100%</button>
            <button type="button" class="hbtn" id="me-fit" title="Fit map (F)" aria-keyshortcuts="F">Fit</button>
            <button type="button" class="hbtn" id="me-grid" aria-pressed="false" aria-keyshortcuts="G" title="Toggle grid (G)">Grid</button>
          </div>
        </div>
        <div class="me-zoom-control" id="me-zoom-control" hidden>
          <label for="me-zoom-sensitivity">Zoom sensitivity</label>
          <input id="me-zoom-sensitivity" type="range" min="25" max="200" step="5" value="100" aria-valuetext="100%">
          <output id="me-zoom-sensitivity-value" for="me-zoom-sensitivity">100%</output>
        </div>
        <label id="me-brush-controls" class="me-brush" hidden>Brush <input id="me-brush" type="range" min="1" max="128" value="5"> <output id="me-brush-size">5 px</output></label>
        <div class="me-viewport">
          <canvas id="me-canvas" tabindex="0" aria-label="Occupancy map and waypoints"></canvas>
          <p id="me-empty">Open a PGM map or its ROS YAML.</p>
          <span id="me-waypoint-mode" class="me-waypoint-mode" role="status" hidden></span>
          <div class="me-map-caption" id="me-caption" hidden>
            <span id="me-scale"></span><span id="me-resolution"></span>
          </div>
        </div>
        <div class="me-map-footer"><span id="me-coordinates"></span><span id="me-tool-hint"></span></div>
        <p class="me-shortcuts" aria-label="Keyboard shortcuts"><span><kbd>V</kbd> Select</span><span><kbd>H</kbd> Pan</span><span><kbd>P</kbd> Pen</span><span><kbd>E</kbd> Eraser</span><span><kbd>C</kbd> Cost Pen</span><span><kbd>X</kbd> Cost Eraser</span><span><kbd>W</kbd> Waypoint</span><span><kbd>L</kbd> Landmark</span><span><kbd>Ctrl+Z</kbd> Undo</span><span><kbd>Ctrl+Shift+Z</kbd> Redo</span><span><kbd>F</kbd> Fit</span><span><kbd>G</kbd> Grid</span><span><kbd>0</kbd> Native</span><span><kbd>+</kbd><kbd>−</kbd> Zoom</span></p>
      </section>
      <div class="me-column-divider" id="me-column-divider" role="separator" tabindex="0"
           aria-orientation="vertical" aria-label="Resize map and editor panels" aria-controls="me-map-panel"
           aria-valuenow="68" title="Drag to resize"></div>
      <aside class="me-sidebar" aria-label="Editor panels">
        <details class="me-card me-disclosure" id="me-layer-panel">
          ${sectionSummary('layers', 'Layers')}
          <div class="me-layers">${layerMarkup}</div>
          <details class="me-disclosure me-appearance-settings" id="me-appearance-settings">
            <summary>Path &amp; Waypoints</summary>
            <div class="me-appearance-fields">
              <label for="me-path-width">Path width</label>
              <input id="me-path-width" type="range" min="1" max="10" step="0.5"
                     value="${appearanceDefaults.pathWidth}" data-appearance="pathWidth">
              <output for="me-path-width" data-appearance-value="pathWidth"></output>
              <label for="me-path-color">Generated path color</label>
              <input id="me-path-color" type="color" value="${appearanceDefaults.pathColor}" data-appearance="pathColor">
              <label for="me-link-color">Waypoint links color</label>
              <input id="me-link-color" type="color" value="${appearanceDefaults.linkColor}" data-appearance="linkColor">
              <label for="me-waypoint-color">Waypoint color</label>
              <input id="me-waypoint-color" type="color" value="${appearanceDefaults.waypointColor}" data-appearance="waypointColor">
              <label for="me-waypoint-radius">Waypoint radius</label>
              <input id="me-waypoint-radius" type="range" min="2" max="12" step="1"
                     value="${appearanceDefaults.waypointRadius}" data-appearance="waypointRadius">
              <output for="me-waypoint-radius" data-appearance-value="waypointRadius"></output>
              <label for="me-arrow-size">Arrow size</label>
              <input id="me-arrow-size" type="range" min="25" max="200" step="5"
                     value="${appearanceDefaults.arrowSize}" data-appearance="arrowSize" data-unit="%">
              <output for="me-arrow-size" data-appearance-value="arrowSize"></output>
              <label class="me-show-numbers"><input type="checkbox" checked data-appearance="showNumbers"> Show waypoint numbers</label>
              <button type="button" class="me-sidebar-action hbtn" id="me-appearance-reset">${sidebarAction('reset', 'Reset appearance')}</button>
            </div>
          </details>
          <div class="me-actions me-layer-actions">
            <button type="button" class="me-sidebar-action hbtn" id="me-open-semantic">${sidebarAction('open', 'Open Semantic Map')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-remove-semantic" hidden>${sidebarAction('clear', 'Remove Semantic Map')}</button>
          </div>
          <ul id="me-semantic-legend" class="me-semantic-legend" aria-label="Road semantic classes" hidden></ul>
        </details>
        <section class="me-card" id="me-costmap-panel" aria-labelledby="me-costmap-title">
          <div class="me-costmap-heading">
            <div class="me-costmap-title">
              <div class="me-panel-heading">${panelBadge('costmap')}<h2 id="me-costmap-title">Nav2 Costmap</h2></div>
              <span id="me-cost-state" data-state="idle" role="status">Open a map</span>
            </div>
            <button id="me-cost-switch" type="button" role="switch" aria-checked="false"
                    aria-label="Show costmap overlay" disabled><span aria-hidden="true">OFF</span></button>
          </div>
          <p class="me-hint error" id="me-cost-error" hidden></p>
          <details class="me-disclosure me-cost-disclosure" id="me-cost-settings-panel">
            <summary>Cost settings</summary>
            <p class="me-hint">Offline preview using map obstacles, inflation, and any loaded semantic costs.</p>
            <div class="me-fields me-cost-settings">
              <label><span>Inflation radius (m)</span><input id="me-inflation-radius" type="number" min="0" max="10" step="0.05" value="0.75"></label>
              <label><span>Cost scaling</span><input id="me-inflation-scaling" type="number" min="0" max="50" step="0.5" value="3"></label>
              <label><span>Inscribed radius (m)</span><input id="me-inflation-inscribed" type="number" min="0" max="10" step="0.05" value="0.35"></label>
              <label><span>Occupied threshold</span><input id="me-inflation-occupied" type="number" min="0" max="1" step="0.05" value="0.65"></label>
              <label><span>Combine with inflation</span><select id="me-cost-combine"><option value="max">Max (recommended)</option><option value="add">Add</option></select></label>
            </div>
            <div class="me-cost-paint">
              <label><span>Paint class</span><select id="me-cost-class-select"></select></label>
              <label><span>Paint value</span><input id="me-cost-value" type="number" min="0" max="100" step="1" value="50"></label>
              <span class="me-legend-swatch" id="me-cost-swatch" aria-hidden="true"></span>
            </div>
            <div class="me-cost-table" id="me-cost-classes" aria-label="Semantic class costs"></div>
            <div class="me-actions me-layer-actions">
              <button type="button" class="me-sidebar-action hbtn" id="me-cost-reset">${sidebarAction('reset', 'Reset cost settings')}</button>
              <button type="button" class="me-sidebar-action hbtn" id="me-cost-clear">${sidebarAction('clear', 'Clear Cost Edits')}</button>
            </div>
            <p class="me-hint" id="me-cost-status" role="status"></p>
          </details>
        </section>
        <details class="me-card me-disclosure" id="me-waypoints-panel" open>
          ${sectionSummary('waypoint', 'Waypoints', 'me-count')}
          <div class="me-bulk-bar">
            <label class="me-checkbox"><input type="checkbox" id="me-select-all"> Select All</label>
            <span id="me-selected-count">0 selected</span>
            <button type="button" class="me-sidebar-action hbtn danger" id="me-delete-selected" disabled>${sidebarAction('trash', 'Delete Selected')}</button>
          </div>
          <div id="me-list" class="me-list"></div>
          <div class="me-actions me-waypoint-actions">
            <button type="button" class="me-sidebar-action hbtn" id="me-up">${sidebarAction('up', 'Move Up')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-down">${sidebarAction('down', 'Move Down')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-insert" aria-pressed="false" disabled>${sidebarAction('insert', 'Insert Waypoint')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-generate-path" aria-pressed="false">${sidebarAction('path', 'Generate Path')}</button>
          </div>
        </details>
        <section class="me-card" id="me-inspector" hidden>
          <div class="me-inspector-heading">
            <header class="me-card-head"><div class="me-panel-heading">${panelBadge('waypoint')}<h2 id="me-inspector-title"></h2></div><span id="me-edit-state">Read only</span></header>
            <div class="me-actions" id="me-edit-controls" hidden>
              <button type="button" class="me-sidebar-action primary-button" id="me-apply-edit">${sidebarAction('apply', 'Apply Changes')}</button>
              <button type="button" class="me-sidebar-action hbtn" id="me-cancel-edit">${sidebarAction('clear', 'Cancel')}</button>
            </div>
          </div>
          <div id="me-summary"></div>
          <button type="button" class="me-sidebar-action hbtn" id="me-edit-waypoint">${sidebarAction('edit', 'Edit Waypoint')}</button>
          <div id="me-edit-fields" hidden>
            <div class="me-fields" id="me-pose"></div>
            <div id="me-arrival-editor">
              <h3>Arrival Actions</h3>
              <div id="me-pose-actions"></div>
              <div class="me-fields" id="me-actions"></div>
              <button type="button" class="me-sidebar-action hbtn" id="me-delete">${sidebarAction('trash', 'Delete Waypoint')}</button>
            </div>
          </div>
        </section>
        <details class="me-card me-disclosure" id="me-landmark-panel" hidden>
          ${sectionSummary('landmark', 'Landmarks', 'me-landmark-count')}
          <div id="me-landmark-list" class="me-list"></div>
          <div class="me-actions me-landmark-actions">
            <button type="button" class="me-sidebar-action hbtn" id="me-landmarks-open">${sidebarAction('open', 'Open Landmarks')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-landmarks-import">${sidebarAction('import', 'Import Landmarks')}</button>
          </div>
        </details>
        <details class="me-card me-disclosure" id="me-format-panel" open>
          ${sectionSummary('format', 'Format Editor')}
          <textarea id="me-format" spellcheck="false" aria-label="Waypoint format YAML"></textarea>
          <div class="me-actions me-format-actions">
            <button type="button" class="me-sidebar-action hbtn" id="me-format-import">${sidebarAction('import', 'Import')}</button>
            <button type="button" class="me-sidebar-action hbtn" id="me-format-export">${sidebarAction('export', 'Export Format')}</button>
            <button type="button" class="me-sidebar-action primary-button" id="me-format-apply">${sidebarAction('apply', 'Update Format')}</button>
          </div>
          <p class="me-status" id="me-format-status" role="status"></p>
        </details>
      </aside>
    </div>
  `;
  document.querySelector('.workspace').append(page);

  const nav = document.createElement('button');
  nav.type = 'button';
  nav.className = 'nav-item';
  nav.dataset.page = 'map-editor';
  nav.title = 'Map Editor';
  nav.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="m3 6 6-3 6 3 6-3v7M3 6v15l6-3 4 2M9 3v15m6-12v5"/><path d="m14 17 5-5 2 2-5 5-3 1z"/></svg><span>Map Editor</span>';
  nav.onclick = () => setPage('map-editor');
  document.querySelector('.nav-item[data-page="files"]').before(nav);
  if (PAGE === 'map-editor') setPage(PAGE);

  const el = id => document.getElementById(id);
  const zoomSensitivity = el('me-zoom-sensitivity');
  const appearanceControls = [...page.querySelectorAll('[data-appearance]')];
  const opacityControls = [...page.querySelectorAll('[data-opacity]')];
  const sidebarPanels = [...page.querySelectorAll('.me-sidebar details[id]')];
  const editorLayout = page.querySelector('.me-layout');
  const editorSidebar = page.querySelector('.me-sidebar');
  const columnDivider = el('me-column-divider');
  const canvas = el('me-canvas');
  const context = canvas.getContext('2d');
  const layerBuffer = document.createElement('canvas');
  const layerContext = layerBuffer.getContext('2d');
  const defaultFormat = {version: '1.0', format: {
    number: 'int', x: 'float', y: 'float', angle_radians: 'float', rotate: 'float', stop: 'bool',
    e_stop: 'bool', wait_time: 'float', change_map: 'string', threshold: 'float', initial_pose: 'pose',
    speech: 'string', person_area: 'bool', manual: 'bool', navigation_mode: 'string',
  }};
  const poseKeys = new Set(['number', 'x', 'y', 'angle_radians', 'angle_degrees']);
  const actionDefaults = {rotate: 0, stop: false, wait_time: 0, change_map: '',
    threshold: -1, initial_pose: null, speech: '', person_area: false, manual: false};
  const actionHelp = {
    navigation_mode: {
      description: 'WPに到達したら指定の走行モードを適用します。指定と現在のモードが同じときも設定を再適用し、完了後に次のWPへ進みます。到達距離は通常0.5 mで、thresholdを指定すると変更できます。',
      example: 'navigation_mode: wait_normal',
      usage: '坂の手前で「待機優先（wait_normal）」、坂の先で「通常（normal）」を設定します。',
    },
    change_map: {
      description: '到達時に地図を切り替えます。切替先と同名・同じ相対階層のウェイポイントYAMLがあれば、そのルートを読み込み、先頭WPで初期位置を設定します。通常は先頭WPの向きも使います。「現在の向きを維持」を有効にすると、切替前の向きを引き継ぎます。',
      example: 'change_map: 15F-1126-2',
      usage: '建物の別フロアへ移る地点で、Choose Mapから切替先の地図を選びます。',
    },
    rotate: {
      description: 'ルート形式に残っている回転用の項目です。現在の mv_goal は値を読み込みますが、到達時の旋回には使いません。',
      example: 'rotate: 0.0',
      usage: '通常は空欄のままにします。地図上のWPの向きは Heading (°) で設定します。',
    },
    stop: {
      description: '到達時にNav2の走行を一時停止します。SiriusFaceの「行動指示」で「LLMなし（直接）」を選び、「再開して」と送ると、llm_goal が次のWPへの再開を指示します。ターミナルからは、mv_goalと同じROSドメインで下のコマンドを使います。/stop=false は電子緊急停止の解除です。YAMLの stop: false は、このWPで一時停止しない設定です。',
      example: 'stop: true',
      usage: 'ドアの手前で停止し、人が開けたあとに走行を再開します。',
      command: "ros2 topic pub --once /nav_control std_msgs/msg/String '{data: resume}'",
    },
    e_stop: {
      description: '到達時に電子緊急停止のONまたはOFFを要求します。OFFはRoboteqの最新状態がONの場合に送信します。空欄なら電子緊急停止の状態を変更しません。',
      example: 'e_stop: true',
      usage: '手押しに切り替える地点で電子緊急停止をONにします。',
    },
    wait_time: {
      description: '到達時に指定した秒数だけ待機してから、ルートの走行を続けます。',
      example: 'wait_time: 5.0',
      usage: '案内地点で5秒間停止し、その後に次のWPへ進みます。',
    },
    threshold: {
      description: 'WPまでの直線距離がこの値（m）未満になると到達扱いになります。空欄または -1 は起動時の設定を使います（既定2.0 m）。停止、電子緊急停止、待機、人物探索、初期位置設定、地図切り替えが付いたWPは0.5 m固定です。',
      example: 'threshold: 0.3',
      usage: '坂の境目の直後に置いた通過WPで、手前から次のWPに切り替わるのを防ぎます。',
    },
    speech: {
      description: '到達時にSiriusFaceがセリフを読み上げます。「表情タグを挿入」で、セリフの途中にも表情や演出を入れられます。',
      example: 'speech: "[happy][sparkle]到着したのだ！"',
      usage: 'タグを入れた位置で表情や演出が変わります。',
    },
    person_area: {
      description: '人物探索エリアへの到達を通知し、明示的な再開指示まで走行を停止します。',
      example: 'person_area: true',
      usage: '人物探索を行う地点で待機し、探索側から再開指示を受けて次のWPへ進みます。',
    },
    manual: {
      description: '手動で記録・配置したWPを示す目印です。到達時の追加動作はありません。',
      example: 'manual: true',
      usage: '自動記録したルートに、人があとから追加したWPを見分けやすくします。',
    },
    initial_pose: {
      description: '到達後、現在の地図上で自己位置を再設定します。対象WPの位置を選べます。「現在の向きを維持」を有効にすると位置だけを再設定します。',
      example: 'initial_pose:\n  x: 0.35\n  y: 0.15\n  yaw_mode: current',
      usage: '周回の終点で、位置だけを先頭WPに合わせ、到着時の車体の向きを維持します。',
    },
  };
  const actionColors = {configured: '#ff0000', manual: '#00aa00', badge: '#323232'};
  const costDefaults = {inflation_radius: 0.75, cost_scaling: 3.0, inscribed_radius: 0.35,
    occupied_thresh: 0.65, negate: 0};
  const state = {
    rasters: {map: null, semantic: null, texture: null, costmap: null, inflation: null},
    get map() { return (this.rasters.map || this.rasters.semantic)?.map; },
    route: null, path: '', saved: '', selected: -1, waypointPage: 0,
    mode: 'select', grid: false, undo: [], redo: [], view: null, drag: null,
    draft: null, draftMode: 'all', strokes: [], savedStrokes: [], landmarks: [], savedLandmarks: [],
    format: defaultFormat, classLabels: [], classCosts: {}, costStrokes: [], costToken: '',
    costRequest: 0, costTimer: 0, combine: 'max', inflation: {...costDefaults},
    generatedPath: null, failedEdges: [], generatedKey: '', showGeneratedPath: false,
    checkedWaypoints: new Set(),
    costPaint: {id: null, value: 50, color: [255, 0, 0]},
    layers: Object.fromEntries(Object.keys(layerNames).map(name => [name, {visible: true, opacity: 1}])),
  };
  const costLayers = ['costmap', 'inflation'];
  for (const name of costLayers) {
    state.layers[name].visible = false;
    page.querySelector('[data-layer="' + name + '"]').checked = false;
  }
  const layerVisible = name => state.layers[name].visible && state.layers[name].opacity > 0;

  function node(tag, content, className) {
    const result = document.createElement(tag);
    if (content) result.textContent = content;
    if (className) result.className = className;
    return result;
  }

  function status(message, error = false) {
    el('me-status').textContent = message;
    el('me-status').classList.toggle('error', error);
  }

  async function get(endpoint, path) {
    const suffix = path === undefined ? '' : '?path=' + encodeURIComponent(path);
    const response = await fetch(endpoint + suffix, {cache: 'no-store', signal: AbortSignal.timeout(10000)});
    const payload = await response.json();
    if (!response.ok) throw Error(payload.error === 'auth' ? 'Sign in to continue.' : payload.error || 'Could not open the file.');
    return payload;
  }

  let navigationModeOptions;
  async function loadNavigationModeOptions(select, currentMode) {
    try {
      navigationModeOptions ??= get('/api/navigation_modes').then(({modes}) => {
        if (!modes?.length) throw Error('走行モード一覧を取得できません。');
        return modes;
      }).catch(error => { navigationModeOptions = null; throw error; });
      const modes = await navigationModeOptions;
      if (!select.isConnected) return;
      const options = [new Option('設定なし', ''),
        ...modes.map(({mode, label}) => new Option(`${label} (${mode})`, mode))];
      if (currentMode && !modes.some(mode => mode.mode === currentMode)) {
        options.push(new Option(`${currentMode}（未対応）`, currentMode));
      }
      select.replaceChildren(...options);
      select.value = currentMode || '';
      select.disabled = false;
    } catch {
      if (select.isConnected) select.after(node('small', '走行モード一覧を取得できません。', 'me-hint'));
    }
  }

  async function post(endpoint, body) {
    const response = await fetch('/api/map-editor/' + endpoint, {
      method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body),
    });
    const payload = await response.json();
    if (!response.ok) {
      throw Object.assign(Error(payload.error || 'The request failed.'),
        {overwrite: payload.overwrite, existing: payload.existing});
    }
    return payload;
  }

  const rows = () => state.route?.waypoints || [];
  const current = () => rows()[state.selected];
  const routeKey = () => JSON.stringify(rows().map((row, index) => {
    const item = index === state.selected && state.draft ? state.draft : row;
    return [item.number, item.x, item.y, item.angle_radians];
  }));
  const degrees = radians => Number((radians * 180 / Math.PI).toFixed(7));
  const radians = value => value * Math.PI / 180;
  const basename = name => name.split('/').pop();
  const snapshot = () => ({
    route: structuredClone(state.route), selected: state.selected, waypointPage: state.waypointPage,
    strokes: state.strokes, landmarks: state.landmarks, costStrokes: state.costStrokes,
    classCosts: structuredClone(state.classCosts), inflation: {...state.inflation}, combine: state.combine,
  });
  const routeDirty = () => Boolean(state.route && JSON.stringify(state.route) !== state.saved);
  const changed = (current, saved) => JSON.stringify(current) !== JSON.stringify(saved);
  const drawingDirty = () => changed(state.strokes, state.savedStrokes);
  const landmarksDirty = () => changed(state.landmarks, state.savedLandmarks);
  const draftDirty = () => state.draft && changed(state.draft, current());
  const replaceAllowed = () => !(routeDirty() || draftDirty()) || confirm('Discard unsaved waypoint edits?');

  function remember(before) {
    state.undo.push(before);
    if (state.undo.length > 40) state.undo.shift();
    state.redo.length = 0;
  }

  function edit(change, cost = false) {
    const previous = snapshot();
    change();
    remember(previous);
    render();
    if (cost) scheduleCostmap(0);
  }

  function historyStep(undo) {
    const from = undo ? state.undo : state.redo;
    const to = undo ? state.redo : state.undo;
    if (!from.length || !leaveWaypointEdit()) return;
    to.push(snapshot());
    Object.assign(state, from.pop());
    render();
    scheduleCostmap(0);
  }

  function setRoute(document, path, redraw = true) {
    state.route = document;
    state.path = path;
    state.saved = JSON.stringify(document);
    state.selected = -1;
    state.waypointPage = 0;
    state.draft = null;
    state.checkedWaypoints.clear();
    state.undo.length = 0;
    state.redo.length = 0;
    setMode('select');
    if (redraw) render();
  }

  function field(container, label, value, change, options = {}) {
    const wrapper = options.help ? node('div', '', 'me-action-field') : node('label');
    const input = node(options.type === 'bool' || options.choices ? 'select' : 'input');
    if (options.help) {
      input.id = 'me-action-input-' + options.key;
      const title = node('label', label);
      title.htmlFor = input.id;
      wrapper.append(actionHeading(title, options.key, options.typeHint));
    } else {
      wrapper.append(node('span', label));
    }
    if (options.type === 'bool' || options.choices) {
      const choices = options.choices || [['', options.typeHint || 'Unset'], ['true', 'true'], ['false', 'false']];
      for (const [key, title] of choices) {
        const option = node('option', title);
        option.value = key;
        input.append(option);
      }
    } else {
      input.type = options.type || 'text';
      if (options.typeHint) input.placeholder = options.typeHint;
    }
    if (options.typeHint) input.dataset.typeHint = options.typeHint;
    input.value = value ?? '';
    if (input.type === 'number') input.step = options.integer ? '1' : 'any';
    if (options.key) input.dataset.field = options.key;
    input.onchange = () => {
      try {
        if (input.value === '' && options.optional) change(undefined);
        else if (options.type === 'bool') change(input.value === 'true');
        else if (input.type === 'number') {
          const number = input.valueAsNumber;
          if (!Number.isFinite(number) || (options.integer && !Number.isSafeInteger(number))) {
            throw Error(label + (options.integer ? ' requires an integer.' : ' requires a number.'));
          }
          change(number);
        } else change(options.json ? JSON.parse(input.value) : input.value);
        status('');
      } catch (error) {
        input.value = value ?? '';
        status(error.message, true);
      }
    };
    input.disabled = Boolean(options.disabled);
    wrapper.append(input);
    container.append(wrapper);
    return input;
  }

  function actionHeading(title, key, type) {
    const header = node('div', '', 'me-action-heading');
    const button = node('button', '', 'me-action-info');
    const icon = node('span', 'i');
    icon.setAttribute('aria-hidden', 'true');
    button.append(icon);
    button.type = 'button';
    button.setAttribute('aria-label', title.textContent + 'の説明と使用例');
    button.setAttribute('aria-haspopup', 'dialog');
    button.onclick = () => {
      const example = {int: '1', float: '1.5', bool: 'true', string: '"入力例"', pose: '{x: 0.0, y: 0.0, yaw: 0.0}'}[type];
      const help = Object.hasOwn(actionHelp, key) ? actionHelp[key] : {
        description: `Format Editorで追加した独自の項目です。入力型は ${type} です。到達時の動作は、この項目を読み取る走行プログラムで定義します。`,
        example: `${key}: ${example ?? '"入力例"'}`,
        usage: '走行プログラム側が対応する項目名と値を指定します。',
      };
      el('me-action-help-title').textContent = title.textContent;
      el('me-action-help-description').textContent = help.description;
      el('me-action-help-example').textContent = help.example;
      el('me-action-help-usage').textContent = help.usage;
      const command = el('me-action-help-command');
      command.textContent = help.command ?? '';
      command.parentElement.hidden = !help.command;
      actionHelpDialog.showModal();
    };
    header.append(title, button);
    return header;
  }

  function waypointActions(waypoint, includeManual = false) {
    return Object.entries(waypoint).filter(([key, value]) =>
      !poseKeys.has(key) && value != null && value !== actionDefaults[key]
      && (includeManual || key !== 'manual')
      && (typeof value !== 'string' || value.trim() !== ''));
  }

  function renderInspector() {
    const waypoint = current();
    el('me-inspector').hidden = !waypoint;
    if (!waypoint) return;
    el('me-inspector-title').textContent = 'Waypoint ' + waypoint.number;
    const summary = el('me-summary');
    const draft = state.draft;
    const mode = state.draftMode;
    summary.hidden = Boolean(draft);
    el('me-edit-state').textContent = draft ? {all: 'Editing', position: 'Position', heading: 'Heading · Position locked'}[mode] : 'Read only';
    el('me-edit-fields').hidden = !draft;
    el('me-edit-controls').hidden = !draft;
    el('me-edit-waypoint').hidden = Boolean(draft);
    if (!draft) {
      summary.replaceChildren();
      const details = node('dl', '', 'me-summary-list');
      details.append(node('dt', 'Coordinates'), node('dd', waypoint.x.toFixed(3) + ', ' + waypoint.y.toFixed(3) + ' m'),
        node('dt', 'Heading'), node('dd', waypoint.angle_radians.toFixed(3) + ' rad'));
      if (waypoint.manual === true) details.append(node('dt', '記録方法'), node('dd', '手動記録'));
      summary.append(details, node('h3', 'Arrival Actions'));
      const actions = node('dl', '', 'me-summary-list');
      for (const [key, value] of waypointActions(waypoint)) {
        const label = key === 'navigation_mode' ? '走行モード切り替え' :
          key === 'e_stop' ? '電子緊急停止 (e_stop)' : key;
        const display = key === 'e_stop' ? (value ? 'ON' : 'OFF') :
          typeof value === 'object' ? JSON.stringify(value) : String(value);
        actions.append(node('dt', label), node('dd', display));
      }
      summary.append(actions.childElementCount ? actions : node('p', 'No configured actions.', 'me-hint'));
      return;
    }
    const pose = el('me-pose');
    pose.replaceChildren();
    const bind = (key, value) => {
      const hadMapChange = Boolean(draft.change_map);
      if (value === undefined) delete draft[key];
      else draft[key] = value;
      if (key === 'change_map' && hadMapChange !== Boolean(value)) {
        if (!value && draft.initial_pose?.position_mode === 'first_waypoint') delete draft.initial_pose;
        renderInspector();
      }
      draw();
    };
    field(pose, 'X (m)', draft.x, value => bind('x', value), {type: 'number', key: 'x', disabled: mode === 'heading'});
    field(pose, 'Y (m)', draft.y, value => bind('y', value), {type: 'number', key: 'y', disabled: mode === 'heading'});
    field(pose, 'Heading (°)', degrees(draft.angle_radians), value => bind('angle_radians', radians(value)),
      {type: 'number', key: 'angle_radians', disabled: mode === 'position'});
    el('me-arrival-editor').hidden = mode !== 'all';
    if (mode !== 'all') return;

    const actions = el('me-actions');
    actions.replaceChildren();
    field(actions, '電子緊急停止 (e_stop)', draft.e_stop, value => bind('e_stop', value), {
      key: 'e_stop', type: 'bool', optional: true, help: true,
      choices: [['', '変更しない'], ['true', 'ON'], ['false', 'OFF（現在ONの場合）']],
    });
    const navigationMode = field(actions, '走行モード切り替え', draft.navigation_mode, value => bind('navigation_mode', value), {
      key: 'navigation_mode', optional: true, help: true, disabled: true,
      choices: [['', '設定なし'], ...(draft.navigation_mode ? [[draft.navigation_mode, draft.navigation_mode]] : [])],
    });
    loadNavigationModeOptions(navigationMode, draft.navigation_mode);
    const checkbox = (container, id, label, checked, change) => {
      const wrapper = node('label', '', 'me-checkbox');
      const input = node('input');
      input.type = 'checkbox';
      input.id = id;
      input.checked = checked;
      input.onchange = () => { change(input.checked); renderInspector(); };
      wrapper.append(input, label);
      container.append(wrapper);
    };
    const format = Object.entries({change_map: 'string', ...state.format.format});
    for (const [key, type] of format) {
      if (poseKeys.has(key) || ['initial_pose', 'e_stop', 'navigation_mode'].includes(key)) continue;
      const numeric = type === 'int' || type === 'float';
      const value = draft[key];
      const mapChange = key === 'change_map';
      const group = mapChange ? node('div', '', 'me-change-map') : actions;
      const positionOnly = draft.initial_pose?.position_mode === 'first_waypoint';
      const input = field(group, key === 'manual' ? '手動記録 (manual)' : key,
        type === 'pose' && value != null ? JSON.stringify(value) : value, item => bind(key, item),
        {type: numeric ? 'number' : type === 'bool' ? 'bool' : 'text', key, optional: true, integer: type === 'int',
          typeHint: type, json: type === 'pose', help: true, disabled: mapChange && draft.initial_pose != null && !positionOnly});
      if (key === 'speech') {
        const insert = node('button', '＋ 表情タグを挿入', 'hbtn me-speech-tag-trigger');
        insert.type = 'button';
        insert.setAttribute('aria-haspopup', 'dialog');
        insert.onclick = () => editSpeechTag(input);
        input.after(insert);
      }
      if (mapChange) {
        const choose = node('button', 'Choose Map', 'hbtn');
        choose.type = 'button';
        choose.disabled = input.disabled;
        choose.onclick = () => pick('change-map', undefined, name => {
          if (state.draft !== draft) return;
          input.value = name;
          bind(key, name);
        });
        group.append(choose);
        const options = node('div', '', 'me-change-map-options');
        if (value) {
          checkbox(options, 'me-map-keep-heading', '切り替え時に現在の向きを維持', positionOnly, enabled => {
            if (enabled) draft.initial_pose = {position_mode: 'first_waypoint', yaw_mode: 'current'};
            else delete draft.initial_pose;
          });
        }
        if (input.disabled) options.append(node('p', '地図を選ぶには、到達後の初期位置設定をオフにしてください。', 'me-hint'));
        if (options.childElementCount) group.append(options);
        actions.append(group);
      }
    }
    const structured = el('me-pose-actions');
    structured.replaceChildren();
    structured.hidden = Boolean(draft.change_map);
    if (structured.hidden) return;
    structured.append(actionHeading(node('h4', 'Initial Pose'), 'initial_pose', 'pose'));
    const initial = draft.initial_pose;
    checkbox(structured, 'me-initial', '到達後に初期位置を設定', Boolean(initial), enabled => {
      if (enabled) draft.initial_pose = {x: draft.x, y: draft.y, yaw: draft.angle_radians};
      else delete draft.initial_pose;
    });
    if (!initial) return;
    const keepHeading = initial.yaw_mode === 'current';
    checkbox(structured, 'me-keep-heading', '現在の向きを維持', keepHeading, enabled => {
      if (enabled) initial.yaw_mode = 'current';
      else {
        initial.yaw_mode = 'fixed';
        initial.yaw ??= draft.angle_radians;
      }
    });
    const initialPose = node('div', '', 'me-fields');
    structured.append(initialPose);
    const targetLabel = node('label', '', 'me-initial-target');
    const target = node('select');
    const placeholder = node('option', 'ウェイポイントを選択');
    placeholder.value = '';
    placeholder.disabled = true;
    target.append(placeholder);
    const waypoints = rows();
    const poseAt = index => index === state.selected ? draft : waypoints[index];
    let matchingWaypoint = '';
    for (const [index, waypoint] of waypoints.entries()) {
      const option = node('option', `WP ${waypoint.number}`);
      option.value = String(index);
      target.append(option);
      const pose = poseAt(index);
      if (matchingWaypoint === '' && pose.x === initial.x && pose.y === initial.y &&
          (keepHeading || pose.angle_radians === initial.yaw)) matchingWaypoint = option.value;
    }
    target.value = matchingWaypoint;
    targetLabel.append(node('span', '初期位置に使うウェイポイント'), target);
    initialPose.append(targetLabel);
    const xInput = field(initialPose, '初期位置 X (m)', initial.x, value => { initial.x = value; target.value = ''; }, {type: 'number', key: 'initial-x'});
    const yInput = field(initialPose, '初期位置 Y (m)', initial.y, value => { initial.y = value; target.value = ''; }, {type: 'number', key: 'initial-y'});
    const yawInput = keepHeading ? null : field(initialPose, '初期の向き (°)', degrees(initial.yaw),
      value => { initial.yaw = radians(value); target.value = ''; }, {type: 'number', key: 'initial-yaw'});
    target.onchange = () => {
      const waypoint = poseAt(Number(target.value));
      xInput.value = initial.x = waypoint.x;
      yInput.value = initial.y = waypoint.y;
      if (yawInput) {
        initial.yaw = waypoint.angle_radians;
        yawInput.value = degrees(initial.yaw);
      }
    };
  }

  function leaveWaypointEdit() {
    if (draftDirty() && !confirm('Discard changes to the selected waypoint?')) return false;
    state.draft = null;
    return true;
  }

  function select(index, center = false) {
    if (index !== state.selected && !leaveWaypointEdit()) return false;
    if (index !== state.selected && insertAfterWaypoint !== null) setMode('select');
    state.selected = index;
    if (center && current() && state.view) {
      const {x, y} = state.draft || current();
      const point = worldToPixel(x, y);
      if (insidePlacement(point)) {
        state.view.x = canvas.clientWidth / 2 - point.x * state.view.scale;
        state.view.y = canvas.clientHeight / 2 - point.y * state.view.scale;
      }
    }
    refreshWaypointSelection();
    scrollSelectedWaypoint();
    return true;
  }

  function refreshWaypointSelection() {
    for (const button of el('me-list').querySelectorAll('.me-waypoint[data-index]')) {
      button.setAttribute('aria-pressed', String(Number(button.dataset.index) === state.selected));
    }
    el('me-up').disabled = Boolean(state.draft) || state.selected < 1;
    el('me-down').disabled = Boolean(state.draft) || state.selected < 0 || state.selected >= rows().length - 1;
    el('me-insert').disabled = !state.map || !current() || Boolean(state.draft);
    renderInspector();
    renderToolHint();
    draw();
  }

  function beginWaypointEdit(mode) {
    if (!current() || state.drag) return;
    if (mode !== 'all' && state.draft && state.draftMode === 'all' && draftDirty()) {
      status('Apply or cancel the current waypoint edits first.', true);
      return;
    }
    state.draft ??= structuredClone(current());
    if (mode === 'heading' && state.draftMode === 'position') {
      state.draft.x = current().x;
      state.draft.y = current().y;
    }
    state.draftMode = mode;
    setMode('select');
    refreshWaypointSelection();
  }

  const followingWaypoint = () => state.mode === 'select' && state.draft && state.draftMode !== 'all';
  function clickSequence(previous, event, target) {
    const touch = event.pointerType === 'touch' || event.sourceCapabilities?.firesTouchEvents;
    let count = event.detail;
    if (target !== previous?.target) count = Math.min(count, 1);
    else if (touch && previous.touch && count === 1 && event.timeStamp - previous.time <= 400 &&
        Math.hypot(event.clientX - previous.x, event.clientY - previous.y) <= 14) {
      count = previous.count + 1;
    }
    return {target, count, touch, time: event.timeStamp, x: event.clientX, y: event.clientY};
  }

  let lastListClick = null;
  const isMultiClick = detail => detail === 2 || detail === 3;
  const clickEditMode = detail => detail === 3 ? 'heading' : 'position';
  function scrollSelectedWaypoint() {
    if (state.selected < 0) return;
    const button = el('me-list').querySelector('.me-waypoint[data-index="' + state.selected + '"]');
    button?.scrollIntoView({block: 'nearest'});
  }

  function pruneWaypointSelection() {
    const available = new Set(rows().map(row => row.number));
    for (const number of state.checkedWaypoints) {
      if (!available.has(number)) state.checkedWaypoints.delete(number);
    }
  }

  function syncWaypointBulk() {
    const count = state.checkedWaypoints.size;
    const total = rows().length;
    const all = el('me-select-all');
    all.disabled = !total;
    all.checked = total > 0 && count === total;
    all.indeterminate = count > 0 && count < total;
    el('me-selected-count').textContent = count + ' selected';
    el('me-delete-selected').disabled = !count || Boolean(state.draft);
  }

  function setWaypointChecked(number, checked) {
    if (checked) state.checkedWaypoints.add(number);
    else state.checkedWaypoints.delete(number);
    syncWaypointBulk();
  }

  function removeSelectedWaypoints() {
    if (state.draft) {
      status('Apply or cancel the current waypoint edits first.', true);
      return;
    }
    const numbers = new Set(state.checkedWaypoints);
    if (!numbers.size) return;
    if (!confirm('Delete ' + numbers.size + ' selected waypoint' + (numbers.size === 1 ? '?' : 's?'))) return;
    edit(() => {
      state.route.waypoints = rows().filter(row => !numbers.has(row.number));
      state.checkedWaypoints.clear();
      state.selected = -1;
      state.draft = null;
    });
  }

  const waypointList = el('me-list');
  const waypointSidebar = waypointList.closest('.me-sidebar');
  let waypointDrag = null;
  let insertAfterWaypoint = null;

  function waypointRowAt(x, y) {
    const hit = document.elementFromPoint(x, y);
    if (!waypointList.contains(hit)) return null;
    const row = hit.closest('.me-waypoint-row');
    if (row || hit !== waypointList) return row;
    // Also accept a drop a few pixels between two rows.
    for (const offset of [-3, 3]) {
      const neighbor = document.elementFromPoint(x, y + offset)?.closest('.me-waypoint-row');
      if (neighbor && waypointList.contains(neighbor)) return neighbor;
    }
    return null;
  }

  function highlightWaypointDrop(row) {
    if (waypointDrag.target === row) return;
    waypointDrag.target?.classList.remove('drop-target');
    waypointDrag.target = row;
    row?.classList.add('drop-target');
  }

  function pauseWaypointScroll() {
    if (!waypointDrag) return;
    cancelAnimationFrame(waypointDrag.frame);
    waypointDrag.frame = 0;
    waypointDrag.lastTime = 0;
    highlightWaypointDrop(null);
  }

  function finishWaypointReorder() {
    if (!waypointDrag) return;
    pauseWaypointScroll();
    waypointDrag.row.classList.remove('dragging');
    waypointDrag = null;
  }

  function scrollWaypointDrag(now) {
    const drag = waypointDrag;
    if (!drag) return;
    drag.frame = 0;
    const rect = waypointList.getBoundingClientRect();
    const sidebar = waypointSidebar.getBoundingClientRect();
    const top = Math.max(rect.top, sidebar.top, 0);
    const bottom = Math.min(rect.bottom, sidebar.bottom, window.innerHeight);
    if (drag.x < rect.left || drag.x >= rect.right || drag.y < top || drag.y >= bottom) {
      pauseWaypointScroll();
      return;
    }
    const edge = Math.min(52, (bottom - top) / 3);
    const nearTop = Math.max(0, 1 - (drag.y - top) / edge);
    const nearBottom = Math.max(0, 1 - (bottom - drag.y) / edge);
    const strength = nearBottom - nearTop;
    if (!strength) {
      drag.lastTime = 0;
      return;
    }
    const elapsed = drag.lastTime ? Math.min(32, now - drag.lastTime) : 16;
    const before = waypointList.scrollTop;
    waypointList.scrollTop += Math.sign(strength) * Math.max(1, Math.round(elapsed * (0.1 + 0.75 * Math.abs(strength))));
    highlightWaypointDrop(waypointRowAt(drag.x, drag.y));
    if (waypointList.scrollTop !== before) {
      drag.lastTime = now;
      drag.frame = requestAnimationFrame(scrollWaypointDrag);
    } else {
      drag.lastTime = 0;
    }
  }

  waypointList.addEventListener('dragover', event => {
    if (!waypointDrag) return;
    event.preventDefault();
    event.dataTransfer.dropEffect = 'move';
    waypointDrag.x = event.clientX;
    waypointDrag.y = event.clientY;
    highlightWaypointDrop(waypointRowAt(event.clientX, event.clientY));
    if (!waypointDrag.frame) waypointDrag.frame = requestAnimationFrame(scrollWaypointDrag);
  });
  waypointList.addEventListener('dragleave', event => {
    if (waypointList.contains(event.relatedTarget)) return;
    if (!waypointList.contains(document.elementFromPoint(event.clientX, event.clientY))) pauseWaypointScroll();
  });
  waypointList.addEventListener('drop', event => {
    if (!waypointDrag) return;
    event.preventDefault();
    const from = waypointDrag.index;
    const target = waypointRowAt(event.clientX, event.clientY);
    finishWaypointReorder();
    if (target) reorderWaypoint(from, Number(target.dataset.dragIndex));
  });
  waypointList.addEventListener('dragend', finishWaypointReorder);

  function renderWaypointList() {
    finishWaypointReorder();
    pruneWaypointSelection();
    const list = waypointList;
    const scrollTop = list.scrollTop;
    const content = document.createDocumentFragment();
    const waypoints = rows();
    const count = waypoints.length;
    const start = 0;
    const end = count;
    for (let index = start; index < end; index++) {
      const waypoint = waypoints[index];
      const row = node('div', '', 'me-waypoint-row');
      row.draggable = !state.draft;
      row.dataset.dragIndex = index;
      row.addEventListener('dragstart', event => {
        if (state.draft) return event.preventDefault();
        finishWaypointReorder();
        waypointDrag = {index, row, x: event.clientX, y: event.clientY, target: null, frame: 0, lastTime: 0};
        event.dataTransfer.effectAllowed = 'move';
        event.dataTransfer.setData('text/plain', String(index));
        row.classList.add('dragging');
      });
      const pick = node('input', '', 'me-waypoint-check');
      pick.type = 'checkbox';
      pick.checked = state.checkedWaypoints.has(waypoint.number);
      pick.setAttribute('aria-label', 'Select waypoint ' + waypoint.number);
      pick.addEventListener('pointerdown', event => event.stopPropagation());
      pick.addEventListener('dragstart', event => { event.preventDefault(); event.stopPropagation(); });
      pick.onchange = () => setWaypointChecked(waypoint.number, pick.checked);
      const handle = node('span', '⠿', 'me-waypoint-handle');
      handle.title = 'Drag to reorder';
      handle.setAttribute('aria-hidden', 'true');
      const button = node('button', '', 'me-waypoint');
      button.type = 'button';
      button.dataset.index = index;
      button.setAttribute('aria-pressed', String(state.selected === index));
      const actions = waypointActions(waypoint);
      const number = node('span', '', 'me-waypoint-number');
      number.append(node('strong', String(waypoint.number).padStart(2, '0')));
      if (actions.length) {
        button.dataset.action = waypoint.manual === true ? 'manual' : 'configured';
        const badge = node('span', actions.length === 1 ? 'Action' : `Actions ${actions.length}`, 'me-waypoint-action');
        badge.title = actions.map(([key]) => key).join(', ');
        number.append(badge);
      }
      button.append(number,
        node('span', '(' + waypoint.x.toFixed(2) + ', ' + waypoint.y.toFixed(2) + ')'),
        node('span', waypoint.angle_radians.toFixed(2) + ' rad', 'muted'));
      button.title = 'Double-click to move · Triple-click to rotate';
      button.onclick = event => {
        lastListClick = clickSequence(lastListClick, event, button);
        if (select(index, true) && isMultiClick(lastListClick.count)) {
          beginWaypointEdit(clickEditMode(lastListClick.count));
        }
      };
      const remove = node('button', '', 'hbtn me-waypoint-delete');
      remove.type = 'button';
      remove.title = 'Delete waypoint ' + waypoint.number;
      remove.setAttribute('aria-label', remove.title);
      remove.innerHTML = sidebarIcon('trash');
      remove.onclick = () => {
        if (removeWaypoint(index)) {
          list.querySelector('[data-index="' + Math.min(index, rows().length - 1) + '"]')?.focus({preventScroll: true});
        }
      };
      row.append(pick, handle, button, remove);
      content.append(row);
    }
    if (!count) content.append(node('p', 'No waypoints.', 'me-hint'));
    list.replaceChildren(content);
    list.scrollTop = scrollTop;
    el('me-count').textContent = count;
    syncWaypointBulk();
  }

  function render() {
    renderWaypointList();
    renderMapLayers();
    const routeLabel = state.route ? (state.path ? basename(state.path) : 'New Route') + (routeDirty() ? ' · Unsaved' : '') : 'No waypoints';
    el('me-route-label').textContent = routeLabel;
    el('me-route-label').title = routeLabel;
    el('me-undo').disabled = !state.undo.length;
    el('me-redo').disabled = !state.redo.length;
    el('me-export').disabled = !state.route && !state.map;
    if (state.generatedPath && state.generatedKey !== routeKey()) {
      state.generatedPath = null;
      state.showGeneratedPath = false;
    }
    const generate = el('me-generate-path');
    generate.disabled = rows().length < 2 || !state.costToken;
    generate.setAttribute('aria-pressed', String(state.showGeneratedPath));
    el('me-caption').hidden = !state.map;
    el('me-landmark-panel').hidden = !state.map;
    for (const mode of ['pan', 'add', 'landmark']) el('me-' + mode).disabled = !state.map;
    for (const mode of ['pen', 'eraser']) el('me-' + mode).disabled = !state.map?.editable;
    for (const mode of ['cost', 'cost-eraser']) el('me-' + mode).disabled = !state.rasters.costmap;
    for (const id of ['fit', 'native', 'grid', 'zoom-in', 'zoom-out']) el('me-' + id).disabled = !state.map;
    renderLandmarks();
    refreshWaypointSelection();
  }

  function worldToPixel(x, y, map = state.map) {
    const {origin: [ox, oy, yaw], resolution, height} = map;
    const dx = x - ox, dy = y - oy;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return {x: (c * dx + s * dy) / resolution, y: height - (-s * dx + c * dy) / resolution};
  }

  function pixelToWorld(x, y, map = state.map) {
    const {origin: [ox, oy, yaw], resolution, height} = map;
    const dx = x * resolution, dy = (height - y) * resolution;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    return {x: ox + c * dx - s * dy, y: oy + s * dx + c * dy};
  }

  function screenToPixel({x, y}) {
    return {x: (x - state.view.x) / state.view.scale, y: (y - state.view.y) / state.view.scale};
  }

  function screenToMapPixel(point, map) {
    if (!map || map === state.map) return screenToPixel(point);
    const base = screenToPixel(point);
    const world = pixelToWorld(base.x, base.y);
    return worldToPixel(world.x, world.y, map);
  }

  function costMap() {
    return state.rasters.costmap?.map || state.rasters.semantic?.map;
  }

  function screenPoint(waypoint) {
    const pixel = worldToPixel(waypoint.x, waypoint.y);
    return {x: state.view.x + pixel.x * state.view.scale, y: state.view.y + pixel.y * state.view.scale};
  }

  function insideMap({x, y}, map = state.map) {
    return x >= 0 && y >= 0 && x < map.width && y < map.height;
  }

  function insidePlacement(pixel) {
    if (insideMap(pixel)) return true;
    const semantic = state.rasters.semantic?.map;
    if (!semantic || semantic === state.map) return false;
    const {x, y} = pixelToWorld(pixel.x, pixel.y);
    return insideMap(worldToPixel(x, y, semantic), semantic);
  }

  function rasterBounds() {
    const corners = Object.values(state.rasters).filter(Boolean).flatMap(({map}) =>
      [[0, 0], [map.width, 0], [0, map.height], [map.width, map.height]].map(([x, y]) => {
        if (map === state.map) return {x, y};
        const world = pixelToWorld(x, y, map);
        return worldToPixel(world.x, world.y);
      }));
    return {left: Math.min(...corners.map(point => point.x)), right: Math.max(...corners.map(point => point.x)),
      top: Math.min(...corners.map(point => point.y)), bottom: Math.max(...corners.map(point => point.y))};
  }

  function fit() {
    if (!state.map || !canvas.clientWidth || !canvas.clientHeight) return;
    const bounds = rasterBounds();
    const scale = fitScale(canvas.clientWidth, canvas.clientHeight, bounds);
    if (scale <= 0) return;
    state.view = {x: (canvas.clientWidth - (bounds.left + bounds.right) * scale) / 2,
      y: (canvas.clientHeight - (bounds.top + bounds.bottom) * scale) / 2, scale, fit: scale, autoFit: true};
    draw();
  }

  function fitScale(width, height, bounds = rasterBounds()) {
    return Math.min((width - 24) / (bounds.right - bounds.left), (height - 24) / (bounds.bottom - bounds.top));
  }

  function paintLayer(name, width, height, ratio, paint, isolate = false) {
    const opacity = state.layers[name].opacity;
    if (!isolate && opacity === 1) return paint(context);
    layerContext.setTransform(ratio, 0, 0, ratio, 0, 0);
    layerContext.clearRect(0, 0, width, height);
    const result = paint(layerContext);
    context.globalAlpha = opacity;
    context.drawImage(layerBuffer, 0, 0, width, height);
    context.globalAlpha = 1;
    return result;
  }

  function rasterTransform(map) {
    if (map === state.map) return {...state.view, angle: 0};
    const origin = pixelToWorld(0, 0, map);
    const {x, y} = screenPoint(origin);
    return {x, y, angle: state.map.origin[2] - map.origin[2],
      scale: state.view.scale * map.resolution / state.map.resolution};
  }

  let tileFrame = 0;
  function drawRaster(ctx, name, width, height, ratio) {
    const raster = state.rasters[name];
    const {map, image, tiles} = raster;
    const {x, y, scale, angle} = rasterTransform(map);
    ctx.save();
    ctx.translate(x, y);
    if (angle) ctx.rotate(angle);
    ctx.scale(scale, scale);
    ctx.imageSmoothingEnabled = !['semantic', 'costmap', 'inflation'].includes(name) && scale < 1;
    ctx.drawImage(image, 0, 0, map.width, map.height);
    const fullSize = image.naturalWidth === map.width && image.naturalHeight === map.height;
    if (fullSize || scale < 0.25 || scale * ratio <= image.naturalWidth / map.width) {
      ctx.restore();
      return fullSize ? 'Native PGM' : 'Preview';
    }
    // Invert the view transform to find the raster cells intersecting the screen.
    const c = Math.cos(angle), s = Math.sin(angle);
    const corners = [[0, 0], [width, 0], [0, height], [width, height]].map(([sx, sy]) => [
      (c * (sx - x) + s * (sy - y)) / scale, (-s * (sx - x) + c * (sy - y)) / scale,
    ]);
    const size = map.tile_size;
    const cols = corners.map(([col]) => col / size), rows = corners.map(([, row]) => row / size);
    const fromCol = Math.max(0, Math.floor(Math.min(...cols)));
    const fromRow = Math.max(0, Math.floor(Math.min(...rows)));
    const toCol = Math.min(Math.ceil(map.width / size), Math.ceil(Math.max(...cols)));
    const toRow = Math.min(Math.ceil(map.height / size), Math.ceil(Math.max(...rows)));
    const visible = new Set();
    let pending = false, failed = false;
    const snap = (value, offset) => angle ? value : (Math.round((offset + value * scale) * ratio) / ratio - offset) / scale;
    ctx.imageSmoothingEnabled = false;
    for (let row = fromRow; row < toRow; row++) {
      for (let col = fromCol; col < toCol; col++) {
        const key = col + ',' + row;
        visible.add(key);
        let tile = tiles.get(key);
        if (!tile) {
          const bitmap = new Image();
          tile = {bitmap, ready: false, failed: false};
          tiles.set(key, tile);
          const finish = ok => {
            tile.ready = ok;
            tile.failed = !ok;
            if (state.rasters[name] !== raster || tiles.get(key) !== tile || tileFrame) return;
            tileFrame = requestAnimationFrame(() => { tileFrame = 0; draw(); });
          };
          bitmap.onload = () => finish(true);
          bitmap.onerror = () => finish(false);
          let source;
          if (name === 'costmap' || name === 'inflation') {
            source = '/api/map-editor/costmap-tile?' + new URLSearchParams({
              token: map.revision, kind: name, col, row,
            });
          } else {
            const endpoint = name === 'texture' ? '/api/map-editor/texture-tile' : '/api/map-editor/tile';
            source = endpoint + '?' + new URLSearchParams({
              path: map.semantic?.palette_path || map.image, revision: map.image_revision, col, row,
            });
          }
          bitmap.src = source;
        }
        if (!tile.ready) {
          pending ||= !tile.failed;
          failed ||= tile.failed;
          continue;
        }
        const left = snap(col * size, x), top = snap(row * size, y);
        const right = snap(col * size + tile.bitmap.naturalWidth, x);
        const bottom = snap(row * size + tile.bitmap.naturalHeight, y);
        ctx.clearRect(left, top, right - left, bottom - top);
        ctx.drawImage(tile.bitmap, left, top, right - left, bottom - top);
      }
    }
    for (const key of tiles.keys()) {
      if (tiles.size <= Math.max(48, visible.size)) break;
      if (!visible.has(key)) tiles.delete(key);
    }
    ctx.restore();
    return failed ? 'Detail unavailable' : pending ? 'Loading detail…' : 'Native PGM';
  }

  function drawCostDraft(context) {
    const stroke = state.drag?.stroke;
    const raster = state.rasters.costmap;
    if (!stroke || !raster) return;
    const {x, y, scale, angle} = rasterTransform(raster.map);
    context.save();
    context.translate(x, y);
    if (angle) context.rotate(angle);
    context.scale(scale, scale);
    const color = stroke.color || [255, 0, 0];
    const alpha = stroke.tool === 'cost-eraser' ? 0.85 : Math.max(0.25, (stroke.value || 0) / 100);
    context.strokeStyle = context.fillStyle = 'rgba(' + color.join(',') + ',' + alpha + ')';
    context.lineWidth = stroke.size;
    context.lineCap = context.lineJoin = 'round';
    const points = stroke.points;
    context.beginPath();
    const [startX, startY] = points[0];
    context.moveTo(startX + 0.5, startY + 0.5);
    for (const [px, py] of points) context.lineTo(px + 0.5, py + 0.5);
    context.stroke();
    context.beginPath();
    context.arc(startX + 0.5, startY + 0.5, stroke.size / 2, 0, Math.PI * 2);
    context.fill();
    context.restore();
  }

  function drawStrokes(context) {
    const {x, y, scale} = state.view;
    const map = state.map;
    context.save();
    context.translate(x, y);
    context.scale(scale, scale);
    context.beginPath();
    context.rect(0, 0, map.width, map.height);
    context.clip();
    const draft = state.drag?.stroke;
    for (const {tool, size, points} of draft ? [...state.strokes, draft] : state.strokes) {
      const light = tool === 'pen' ? map.occupied : 255 - map.occupied;
      context.strokeStyle = context.fillStyle = light === 0 ? '#000' : '#fff';
      context.lineWidth = size;
      context.lineCap = context.lineJoin = 'round';
      context.beginPath();
      const [startX, startY] = points[0];
      context.moveTo(startX + 0.5, startY + 0.5);
      for (const [px, py] of points) context.lineTo(px + 0.5, py + 0.5);
      context.stroke();
      context.beginPath();
      context.arc(startX + 0.5, startY + 0.5, size / 2, 0, Math.PI * 2);
      context.fill();
    }
    context.restore();
  }

  function draw() {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    const bufferWidth = Math.round(width * ratio), bufferHeight = Math.round(height * ratio);
    if (canvas.width !== bufferWidth || canvas.height !== bufferHeight) {
      canvas.width = bufferWidth;
      canvas.height = bufferHeight;
    }
    if (layerBuffer.width !== bufferWidth || layerBuffer.height !== bufferHeight) {
      layerBuffer.width = bufferWidth;
      layerBuffer.height = bufferHeight;
    }
    context.setTransform(ratio, 0, 0, ratio, 0, 0);
    context.imageSmoothingEnabled = false;
    context.clearRect(0, 0, width, height);
    if (!state.map || !state.view) return;
    const {scale} = state.view;
    const drawLayer = (name, content, isolate = false) =>
      paintLayer(name, width, height, ratio, content, isolate);
    const rasters = ['map', 'texture', 'semantic', 'costmap', 'inflation']
      .filter(name => state.rasters[name] && layerVisible(name));
    const displays = rasters.map(name => drawLayer(name, ctx => drawRaster(ctx, name, width, height, ratio), true));
    const display = rasters.length ? rasters.map((name, index) => layerNames[name] + ': ' + displays[index]).join(' · ') : 'Map hidden';
    if (state.rasters.map && layerVisible('drawing')) drawLayer('drawing', drawStrokes);
    if (state.rasters.costmap && state.drag?.stroke?.tool?.startsWith('cost') &&
        state.layers.costmap.visible) drawLayer('costmap', drawCostDraft);
    el('me-resolution').textContent = display + ' · ' + Number(state.map.resolution.toPrecision(3)) + ' m / cell';
    el('me-native').textContent = Math.round(scale * 100) + '%';
    const metresAcross = 85 * state.map.resolution / scale;
    const unit = 10 ** Math.floor(Math.log10(metresAcross));
    const bar = ([5, 2, 1].find(value => value * unit <= metresAcross) || 1) * unit;
    el('me-scale').textContent = Number(bar.toPrecision(2)) + ' m';
    el('me-scale').style.setProperty('--bar-width', bar * scale / state.map.resolution + 'px');
    if (state.grid) drawGrid(width, height);

    const waypoints = state.draft ? rows().map((item, index) => index === state.selected ? state.draft : item) : rows();
    const points = waypoints.map(screenPoint);
    const pathPoints = (state.showGeneratedPath && state.generatedPath?.length
      ? state.generatedPath : waypoints).map(screenPoint);
    if (layerVisible('path')) drawLayer('path', ctx => {
      const failed = new Set(state.showGeneratedPath ? state.failedEdges : []);
      ctx.beginPath();
      pathPoints.forEach((point, index) => {
        if (!index || failed.has(index)) ctx.moveTo(point.x, point.y);
        else ctx.lineTo(point.x, point.y);
      });
      ctx.strokeStyle = state.showGeneratedPath ? appearance.pathColor : appearance.linkColor;
      ctx.lineWidth = appearance.pathWidth;
      ctx.stroke();
      if (!failed.size) return;
      ctx.beginPath();
      ctx.setLineDash([5, 5]);
      ctx.strokeStyle = '#c75018';
      for (const index of failed) {
        const first = pathPoints[index - 1], second = pathPoints[index];
        ctx.moveTo(first.x, first.y);
        ctx.lineTo(second.x, second.y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    });
    const labels = [];
    const selectedPoint = points[state.selected];
    if (selectedPoint) labels.push(selectedPoint);
    const arrowScale = appearance.arrowSize / 100;
    function drawWaypoint(context, point, index, selected = false) {
      const radius = appearance.waypointRadius + (selected ? 3 : 0);
      const extent = Math.max(30, radius + 3 + 12 * arrowScale);
      if (point.x < -extent || point.x > width + extent || point.y < -extent || point.y > height + extent) return;
      const waypoint = waypoints[index];
      const actionCount = waypointActions(waypoint, true).length;
      const markerColor = actionCount ? (waypoint.manual === true ? actionColors.manual : actionColors.configured)
        : appearance.waypointColor;
      const showLabel = selected || !labels.some(label =>
        Math.abs(point.x - label.x) < 42 && Math.abs(point.y - label.y) < 20);
      context.save();
      context.translate(point.x, point.y);
      context.fillStyle = selected ? '#c65917' : markerColor;
      context.strokeStyle = '#fff';
      context.lineWidth = 1.5;
      context.beginPath();
      context.arc(0, 0, radius, 0, 2 * Math.PI);
      context.fill();
      context.stroke();
      if (showLabel) {
        labels.push(point);
        if (appearance.showNumbers) {
          context.font = 'bold 11px sans-serif';
          context.fillText(String(waypoint.number), radius + 5 + (actionCount ? 12 : 0), -radius - 4);
        }
        context.save();
        context.rotate(state.map.origin[2] - waypoint.angle_radians);
        const tail = radius + 3;
        const tip = tail + 12 * arrowScale;
        const head = tip - 5 * arrowScale;
        context.beginPath();
        context.moveTo(tail, 0);
        context.lineTo(tip, 0);
        context.lineTo(head, -4 * arrowScale);
        context.moveTo(tip, 0);
        context.lineTo(head, 4 * arrowScale);
        context.strokeStyle = context.fillStyle;
        context.lineWidth = 2 * arrowScale;
        context.stroke();
        context.restore();
      }
      if (actionCount) {
        const count = String(actionCount);
        const badgeX = radius + 3, badgeY = -radius - 3;
        context.font = 'bold 9px sans-serif';
        context.textAlign = 'center';
        context.textBaseline = 'middle';
        context.fillStyle = actionColors.badge;
        context.beginPath();
        context.ellipse(badgeX, badgeY, Math.max(6, context.measureText(count).width / 2 + 3), 6, 0, 0, 2 * Math.PI);
        context.fill();
        context.fillStyle = '#fff';
        context.fillText(count, badgeX, badgeY);
      }
      context.restore();
    }
    if (layerVisible('waypoints')) drawLayer('waypoints', ctx => {
      points.forEach((point, index) => {
        if (index !== state.selected) drawWaypoint(ctx, point, index);
      });
      if (selectedPoint) drawWaypoint(ctx, selectedPoint, state.selected, true);
    });
    if (layerVisible('landmarks')) drawLayer('landmarks', drawLandmarks);
    const costMode = ['cost', 'cost-eraser'].includes(state.mode);
    if (state.brushCursor && ((layerVisible('drawing') && ['pen', 'eraser'].includes(state.mode)) ||
        (costMode && state.rasters.costmap && layerVisible('costmap')))) {
      const costMap = state.rasters.costmap?.map || state.rasters.semantic?.map;
      const costScale = costMap && costMap !== state.map
        ? scale * costMap.resolution / state.map.resolution : scale;
      context.beginPath();
      context.arc(state.brushCursor.x, state.brushCursor.y,
        Math.max(2, Number(el('me-brush').value) * costScale / 2), 0, Math.PI * 2);
      context.strokeStyle = '#fff';
      context.lineWidth = 3;
      context.stroke();
      context.strokeStyle = costMode && state.mode === 'cost'
        ? 'rgb(' + state.costPaint.color.join(',') + ')' : '#314c84';
      context.lineWidth = 1;
      context.stroke();
    }
  }

  function drawGrid(width, height) {
    const view = state.view, map = state.map;
    const spacing = view.scale / map.resolution;
    const step = spacing * 10 ** Math.ceil(Math.log10(32 / spacing));
    const left = Math.max(0, view.x), top = Math.max(0, view.y);
    const right = Math.min(width, view.x + map.width * view.scale);
    const bottom = Math.min(height, view.y + map.height * view.scale);
    context.beginPath();
    for (let x = view.x + Math.ceil((left - view.x) / step) * step; x < right; x += step) {
      context.moveTo(x, top);
      context.lineTo(x, bottom);
    }
    const originY = view.y + map.height * view.scale;
    for (let y = originY + Math.ceil((top - originY) / step) * step; y < bottom; y += step) {
      context.moveTo(left, y);
      context.lineTo(right, y);
    }
    context.lineWidth = 1;
    context.strokeStyle = '#26486655';
    context.stroke();
  }

  function zoom(factor, anchor = {x: canvas.clientWidth / 2, y: canvas.clientHeight / 2}) {
    if (!state.view) return;
    const point = screenToPixel(anchor);
    const view = state.view;
    const scale = Math.min(Math.max(view.scale * factor, Math.min(view.fit / 2, 1)), Math.max(12, view.fit * 80));
    if (scale === view.scale) return;
    view.scale = scale;
    view.autoFit = false;
    view.x = anchor.x - point.x * view.scale;
    view.y = anchor.y - point.y * view.scale;
    draw();
  }

  function stepZoom(direction) {
    zoom(zoomStep ** (direction * zoomSensitivity.valueAsNumber / 100));
  }

  function setMode(mode, insertAfter = null) {
    if (state.drag) return;
    insertAfterWaypoint = insertAfter;
    state.mode = mode;
    canvas.dataset.mode = mode;
    state.brushCursor = null;
    el('me-insert').setAttribute('aria-pressed', String(insertAfterWaypoint !== null));
    const brush = ['pen', 'eraser', 'cost', 'cost-eraser'].includes(mode);
    el('me-brush-controls').hidden = !brush;
    for (const button of page.querySelectorAll('[data-tool]')) {
      button.setAttribute('aria-pressed', String(button.dataset.tool === mode));
    }
    if (['pen', 'eraser'].includes(mode) && !state.layers.drawing.visible) {
      state.layers.drawing.visible = true;
      page.querySelector('[data-layer="drawing"]').checked = true;
    }
    if (['cost', 'cost-eraser'].includes(mode) && !state.layers.costmap.visible) {
      state.layers.costmap.visible = true;
      page.querySelector('[data-layer="costmap"]').checked = true;
      renderCostmapSwitch();
    }
    renderToolHint();
    draw();
  }

  function renderToolHint() {
    const mode = state.mode;
    const draftMode = state.draft && state.draftMode;
    const inserting = mode === 'add' && insertAfterWaypoint !== null;
    el('me-tool-hint').textContent = {
      select: 'Double-click to move · Triple-click to rotate',
      pan: 'Drag to pan.',
      add: 'Click to place · Drag to set heading · Esc to exit',
      pen: 'Draw occupied cells.',
      eraser: 'Paint free cells.',
      cost: 'Paint cost (0–100).',
      'cost-eraser': 'Erase painted cost.',
      landmark: 'Drag to place a landmark and set its heading.',
    }[mode];
    const indicator = el('me-waypoint-mode');
    indicator.hidden = !state.map || (!inserting && (mode !== 'select' || !draftMode || draftMode === 'all'));
    canvas.toggleAttribute('data-follow-waypoint', !indicator.hidden && !inserting);
    if (inserting) {
      indicator.textContent = 'Insert after WP ' + insertAfterWaypoint + ' · Click the map or drag to set heading · Esc to cancel';
    } else if (!indicator.hidden) {
      indicator.textContent = draftMode === 'heading'
        ? 'Heading · Move the pointer to rotate · Click to confirm'
        : 'Position · Move the pointer · Click to confirm';
    }
  }

  function eventPoint(event) {
    const box = canvas.getBoundingClientRect();
    return {x: event.clientX - box.left, y: event.clientY - box.top};
  }

  function followWaypoint(point) {
    const pixel = screenToPixel(point);
    if (!insidePlacement(pixel)) return false;
    const waypoint = state.draft;
    const pose = el('me-pose');
    if (state.draftMode === 'position') {
      Object.assign(waypoint, pixelToWorld(pixel.x, pixel.y));
      pose.querySelector('[data-field=x]').value = waypoint.x;
      pose.querySelector('[data-field=y]').value = waypoint.y;
    } else {
      const marker = screenPoint(waypoint);
      if (Math.hypot(point.x - marker.x, point.y - marker.y) >= 1) {
        waypoint.angle_radians = Math.atan2(marker.y - point.y, point.x - marker.x) + state.map.origin[2];
        pose.querySelector('[data-field=angle_radians]').value = degrees(waypoint.angle_radians);
      }
    }
    return true;
  }

  canvas.addEventListener('wheel', event => {
    if (!state.view) return;
    const unit = event.deltaMode === WheelEvent.DOM_DELTA_LINE ? 16
      : event.deltaMode === WheelEvent.DOM_DELTA_PAGE ? canvas.clientHeight : 1;
    const pixels = Math.max(-160, Math.min(160, event.deltaY * unit));
    if (!pixels) return;
    event.preventDefault();
    zoom(Math.exp(-pixels * wheelZoomRate * zoomSensitivity.valueAsNumber / 100), eventPoint(event));
  }, {passive: false});

  let canvasClickWaypoint = -1;
  let canvasClickWasDrag = false;
  let lastCanvasClick = null;

  canvas.addEventListener('pointerdown', event => {
    if (!state.view || state.drag || event.button !== 0) return;
    canvasClickWaypoint = -1;
    canvasClickWasDrag = false;
    if (followingWaypoint()) {
      canvas.focus({preventScroll: true});
      return;
    }
    const point = eventPoint(event);
    const pixel = screenToPixel(point);
    let type = 'pan', index = -1;
    if (['add', 'landmark', 'pen', 'eraser', 'cost', 'cost-eraser'].includes(state.mode)) {
      const costMode = state.mode === 'cost' || state.mode === 'cost-eraser';
      const paintMap = costMode ? costMap() : state.map;
      const paintPixel = costMode ? screenToMapPixel(point, paintMap) : pixel;
      const brush = ['pen', 'eraser', 'cost', 'cost-eraser'].includes(state.mode);
      if (!paintMap || (brush ? !insideMap(paintPixel, paintMap) : !insidePlacement(pixel))) return;
      if (state.mode === 'add' && !leaveWaypointEdit()) return;
      type = state.mode;
    } else if (state.mode === 'select' && layerVisible('waypoints')) {
      let distance = Math.max(event.pointerType === 'touch' ? 23 : 12, appearance.waypointRadius + 4);
      rows().forEach((item, candidate) => {
        const waypoint = candidate === state.selected && state.draft ? state.draft : item;
        const marker = screenPoint(waypoint);
        const separation = Math.hypot(point.x - marker.x, point.y - marker.y);
        if (separation < distance) { distance = separation; index = candidate; }
      });
      if (index >= 0) {
        canvasClickWaypoint = index;
        if (!select(index)) return;
        canvas.focus({preventScroll: true});
        if (!state.draft) return;
        type = event.shiftKey ? 'heading' : 'move';
      }
    }
    const insert = type === 'add' && insertAfterWaypoint !== null;
    const afterIndex = insert ? rows().findIndex(waypoint => waypoint.number === insertAfterWaypoint) : -1;
    if (insert && afterIndex < 0) {
      setMode('select');
      status('The insertion waypoint was removed. Select a waypoint again.', true);
      return;
    }
    const marker = index >= 0 ? screenPoint(state.draft) : point;
    const drag = {id: event.pointerId, type, point, marker, moved: false};
    if (type === 'pan') drag.lastPointer = {x: event.clientX, y: event.clientY};
    state.drag = drag;
    if (state.draft) drag.draftBefore = structuredClone(state.draft);
    if (type === 'add') {
      drag.before = snapshot();
      drag.insert = insert;
      state.route ??= {format_version: state.format.version, waypoints: []};
      const number = rows().reduce((max, row) => Math.max(max, row.number), 0) + 1;
      state.selected = insert ? afterIndex + 1 : rows().length;
      rows().splice(state.selected, 0, {number, ...pixelToWorld(pixel.x, pixel.y), angle_radians: 0});
    } else if (type === 'landmark') {
      const names = new Set(state.landmarks.map(item => item.name));
      let number = state.landmarks.length + 1;
      while (names.has('Landmark ' + number)) number++;
      drag.landmark = {name: 'Landmark ' + number, ...pixelToWorld(pixel.x, pixel.y), yaw: 0, aliases: []};
    } else if (['pen', 'eraser', 'cost', 'cost-eraser'].includes(type)) {
      const costMode = type === 'cost' || type === 'cost-eraser';
      const paintMap = costMode ? costMap() : state.map;
      const paintPixel = costMode ? screenToMapPixel(point, paintMap) : pixel;
      drag.stroke = {
        tool: type, size: Number(el('me-brush').value),
        points: [[Math.floor(paintPixel.x), Math.floor(paintPixel.y)]],
      };
      if (costMode) {
        drag.stroke.value = type === 'cost-eraser' ? 0 : state.costPaint.value;
        drag.stroke.color = type === 'cost-eraser' ? [0, 0, 0] : state.costPaint.color.slice();
      }
    }
    canvas.focus({preventScroll: true});
    canvas.setPointerCapture(event.pointerId);
    draw();
  });

  canvas.addEventListener('pointermove', event => {
    if (!state.view) return;
    const point = eventPoint(event), pixel = screenToPixel(point);
    const {x, y} = pixelToWorld(pixel.x, pixel.y);
    el('me-coordinates').textContent = 'X ' + x.toFixed(3) + ' m · Y ' + y.toFixed(3) + ' m';
    if (followingWaypoint()) {
      if (followWaypoint(point)) draw();
      return;
    }
    const drag = state.drag;
    const costMode = state.mode === 'cost' || state.mode === 'cost-eraser';
    if (['pen', 'eraser', 'cost', 'cost-eraser'].includes(state.mode)) {
      const paintMap = costMode ? costMap() : state.map;
      const paintPixel = costMode ? screenToMapPixel(point, paintMap) : pixel;
      state.brushCursor = paintMap && insideMap(paintPixel, paintMap) ? point : null;
      if (drag?.stroke && drag.id === event.pointerId) {
        const points = drag.stroke.points;
        const next = [Math.max(0, Math.min(paintMap.width - 1, Math.floor(paintPixel.x))),
          Math.max(0, Math.min(paintMap.height - 1, Math.floor(paintPixel.y)))];
        const [lastX, lastY] = points.at(-1);
        if (next[0] !== lastX || next[1] !== lastY) points.push(next);
      }
      draw();
      return;
    }
    if (!drag || drag.id !== event.pointerId) return;
    if (drag.type === 'pan') {
      const dx = event.clientX - drag.lastPointer.x, dy = event.clientY - drag.lastPointer.y;
      if (!drag.moved && Math.hypot(dx, dy) <= 3) return;
      drag.moved = true;
      state.view.autoFit = false;
      state.view.x += dx;
      state.view.y += dy;
      drag.lastPointer = {x: event.clientX, y: event.clientY};
      draw();
      return;
    }
    const dx = point.x - drag.point.x, dy = point.y - drag.point.y;
    drag.moved ||= Math.hypot(dx, dy) > 3;
    if (!drag.moved) return;
    canvasClickWaypoint = -1;
    if (drag.type === 'move') {
      const destination = screenToPixel({x: drag.marker.x + dx, y: drag.marker.y + dy});
      if (insidePlacement(destination)) Object.assign(state.draft, pixelToWorld(destination.x, destination.y));
    } else {
      const angle = Math.atan2(drag.marker.y - point.y, point.x - drag.marker.x) + state.map.origin[2];
      if (drag.landmark) drag.landmark.yaw = angle;
      else (state.draft || current()).angle_radians = angle;
    }
    draw();
  });

  function finishDrag(event, cancel = false) {
    const drag = state.drag;
    if (!drag || drag.id !== event.pointerId) return;
    state.drag = null;
    canvasClickWasDrag = cancel || drag.moved;
    if (cancel) canvasClickWaypoint = -1;
    if (drag.type === 'pan') return;
    if (drag.stroke) {
      const costStroke = drag.stroke.tool.startsWith('cost');
      if (!cancel) edit(() => {
        if (costStroke) state.costStrokes = [...state.costStrokes, drag.stroke];
        else state.strokes = [...state.strokes, drag.stroke];
      }, true);
      else draw();
      return;
    }
    if (drag.landmark) {
      if (!cancel) {
        edit(() => { state.landmarks = [...state.landmarks, drag.landmark]; });
        el('me-landmark-panel').open = true;
      } else draw();
      return;
    }
    if (drag.type === 'add') {
      if (cancel) Object.assign(state, drag.before);
      else {
        remember(drag.before);
        if (drag.insert) {
          canvasClickWasDrag = true;
          setMode('select');
        }
      }
      render();
      scrollSelectedWaypoint();
      return;
    }
    if (cancel) state.draft = drag.draftBefore;
    refreshWaypointSelection();
  }

  canvas.addEventListener('pointerup', event => finishDrag(event));
  canvas.addEventListener('pointercancel', event => finishDrag(event, true));
  canvas.addEventListener('lostpointercapture', event => finishDrag(event, true));
  canvas.addEventListener('click', event => {
    if (!state.view || state.mode !== 'select' || event.detail === 0) return;
    if (canvasClickWasDrag) return;
    const following = followingWaypoint();
    const index = following ? state.selected : canvasClickWaypoint;
    canvasClickWaypoint = -1;
    const previous = lastCanvasClick;
    lastCanvasClick = clickSequence(previous, event, index);
    if (following) {
      // The third click of the original gesture switches to heading editing.
      if (state.draftMode === 'position' && previous?.count === 2 && lastCanvasClick.count === 3) {
        beginWaypointEdit('heading');
      } else if (followWaypoint(eventPoint(event))) {
        applyWaypointEdit();
      }
    } else if (index < 0 && state.selected >= 0) {
      if (select(-1)) lastCanvasClick = null;
    } else if (index === state.selected && index >= 0 && isMultiClick(lastCanvasClick.count)) {
      beginWaypointEdit(clickEditMode(lastCanvasClick.count));
    }
  });
  canvas.addEventListener('pointerleave', () => {
    if (!state.brushCursor) return;
    state.brushCursor = null;
    draw();
  });
  canvas.addEventListener('keydown', event => {
    if (!(event.ctrlKey || event.metaKey) || event.key.toLowerCase() !== 'z') return;
    event.preventDefault();
    historyStep(!event.shiftKey);
  });
  let canvasWidth = 0, canvasHeight = 0;
  new ResizeObserver(() => {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    if (!state.view || (state.view.autoFit && state.drag?.type !== 'pan')) fit();
    else {
      if (canvasWidth && canvasHeight) {
        state.view.x += (width - canvasWidth) / 2;
        state.view.y += (height - canvasHeight) / 2;
        state.view.fit = fitScale(width, height);
      }
      draw();
    }
    canvasWidth = width;
    canvasHeight = height;
  }).observe(canvas);

  function moveOrder(offset) {
    const destination = state.selected + offset;
    if (state.draft || !current() || destination < 0 || destination >= rows().length) return;
    edit(() => {
      [rows()[state.selected], rows()[destination]] = [rows()[destination], rows()[state.selected]];
      state.selected = destination;
    });
    scrollSelectedWaypoint();
  }

  function reorderWaypoint(from, to) {
    if (state.draft || !Number.isSafeInteger(from) || from === to ||
        from < 0 || to < 0 || from >= rows().length || to >= rows().length) return;
    edit(() => {
      const [item] = rows().splice(from, 1);
      rows().splice(to, 0, item);
      state.selected = to;
    });
    scrollSelectedWaypoint();
  }

  function removeWaypoint(index) {
    const target = rows()[index];
    if (!target || !confirm('Delete waypoint ' + target.number + '?')) return false;
    if (state.selected === index) state.draft = null;
    edit(() => {
      rows().splice(index, 1);
      state.checkedWaypoints.delete(target.number);
      if (state.selected > index) state.selected--;
      else if (state.selected === index) state.selected = Math.min(index, rows().length - 1);
    });
    return true;
  }

  function drawLandmarks(context) {
    const draft = state.drag?.landmark;
    for (const mark of draft ? [...state.landmarks, draft] : state.landmarks) {
      const point = screenPoint(mark);
      context.save();
      context.translate(point.x, point.y);
      context.fillStyle = '#7c36b0';
      context.strokeStyle = '#fff';
      context.lineWidth = 1.5;
      context.beginPath();
      context.moveTo(0, -8);
      context.lineTo(7, 0);
      context.lineTo(0, 8);
      context.lineTo(-7, 0);
      context.closePath();
      context.fill();
      context.stroke();
      context.font = 'bold 11px sans-serif';
      context.fillText(mark.name, 10, -8);
      context.rotate(state.map.origin[2] - mark.yaw);
      context.strokeStyle = context.fillStyle;
      context.beginPath();
      context.moveTo(7, 0);
      context.lineTo(17, 0);
      context.stroke();
      context.restore();
    }
  }

  function renderLandmarks() {
    el('me-landmark-count').textContent = String(state.landmarks.length);
    const list = el('me-landmark-list');
    const scroll = list.scrollTop;
    const content = document.createDocumentFragment();
    state.landmarks.forEach((mark, index) => {
      const row = node('div', '', 'me-landmark');
      const rename = node('button', mark.name, 'me-waypoint');
      rename.type = 'button';
      rename.title = 'Rename landmark';
      rename.onclick = () => {
        const name = prompt('Landmark name', mark.name)?.trim();
        if (!name || name === mark.name) return;
        if (name.length > 120 || state.landmarks.some(item => item.name === name)) {
          status('Enter a unique landmark name of at most 120 characters.', true);
          return;
        }
        edit(() => { state.landmarks = state.landmarks.map((item, i) => i === index ? {...item, name} : item); });
      };
      const remove = node('button', '×', 'hbtn');
      remove.type = 'button';
      remove.setAttribute('aria-label', 'Delete ' + mark.name);
      remove.onclick = () => edit(() => { state.landmarks = state.landmarks.filter((_, i) => i !== index); });
      row.append(rename, remove);
      content.append(row);
    });
    if (!state.landmarks.length) content.append(node('p', 'No landmarks.', 'me-hint'));
    list.replaceChildren(content);
    list.scrollTop = scroll;
  }

  function landmarksDocument() {
    const {image, resolution, origin} = state.map;
    return {format_version: '1.0', map: {image: basename(image), resolution, origin}, landmarks: state.landmarks};
  }

  function importLandmarksData(data, sourcePath = '', announce = true) {
    if (!state.map) throw Error('Open the landmark map first.');
    if (!Array.isArray(data?.landmarks) || data.landmarks.length > 1000) throw Error('Expected a landmarks array (up to 1,000).');
    if (data.map && (data.map.resolution != null && Math.abs(data.map.resolution - state.map.resolution) > 1e-6 ||
        data.map.origin != null && (!Array.isArray(data.map.origin) || data.map.origin.length !== 3 ||
          !data.map.origin.every((value, index) => Number.isFinite(value) && Math.abs(value - state.map.origin[index]) < 1e-6)))) {
      throw Error('The landmark origin or resolution differs from the open map.');
    }
    const names = new Set();
    const landmarks = data.landmarks.map((item, index) => {
      const name = (typeof item?.name === 'string' ? item.name.trim() : '') || 'Landmark ' + (index + 1);
      const yaw = item?.yaw ?? item?.angle ?? 0;
      const aliases = item?.aliases ?? [];
      if (name.length > 120 || names.has(name) || ![item?.x, item?.y, yaw].every(Number.isFinite) ||
          !Array.isArray(aliases) || !aliases.every(alias => typeof alias === 'string')) {
        throw Error('Invalid landmark ' + (index + 1) + '.');
      }
      names.add(name);
      return {...item, name, yaw, aliases};
    });
    edit(() => { state.landmarks = landmarks; });
    state.savedLandmarks = landmarks;
    if (announce) status(sourcePath ? 'Loaded ' + landmarks.length + ' landmarks from ' + basename(sourcePath) + '.' : 'Imported ' + landmarks.length + ' landmarks.');
    return landmarks.length;
  }

  function importLandmarks(text) {
    return importLandmarksData(JSON.parse(text));
  }

  async function openAssociatedLandmarks(quiet = false) {
    if (!state.rasters.map || !state.map) {
      if (!quiet) status('Open a base map first.', true);
      return 0;
    }
    try {
      const data = await get('/api/map-editor/landmarks', state.map.path);
      if (!data.exists) {
        if (!quiet) status('No ' + basename(state.map.path).replace(/\.ya?ml$/i, '') + '.landmarks.json beside this map.', true);
        return 0;
      }
      return importLandmarksData(data.document, data.path, !quiet);
    } catch (error) {
      if (!quiet) status(error.message, true);
      return 0;
    }
  }

  const fileInput = node('input');
  fileInput.type = 'file';
  fileInput.hidden = true;
  document.body.append(fileInput);
  function importFile(accept, maxBytes, load, report = status) {
    fileInput.value = '';
    fileInput.accept = accept;
    fileInput.onchange = async () => {
      const file = fileInput.files[0];
      if (!file) return;
      try {
        if (file.size > maxBytes) throw Error('Import file is too large.');
        await load(await file.text());
      } catch (error) {
        report(error.message, true);
      }
    };
    fileInput.click();
  }

  function download(name, text, type) {
    const link = node('a');
    const url = URL.createObjectURL(new Blob([text], {type}));
    link.href = url;
    link.download = name;
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  let activeFormatYaml = "version: '1.0'\nformat:\n" +
    Object.entries(defaultFormat.format).map(([key, type]) => '  ' + key + ': ' + type).join('\n') + '\n';
  let formatOverride = false;
  el('me-format').value = activeFormatYaml;
  let formatRequest = 0;
  function formatStatus(message, error = false) {
    const box = el('me-format-status');
    box.textContent = message;
    box.classList.toggle('error', error);
  }
  async function applyFormat(text, announce = true) {
    const request = ++formatRequest;
    try {
      const result = await post('format', {yaml: text});
      if (request !== formatRequest) return;
      state.format = result.document;
      formatOverride = true;
      el('me-format').value = activeFormatYaml = result.yaml;
      try { localStorage.setItem('sirius-waypoint-format', activeFormatYaml); } catch (error) { /* storage is optional */ }
      renderInspector();
      if (announce) formatStatus('Format updated.');
    } catch (error) {
      if (request === formatRequest) formatStatus(error.message, true);
    }
  }

  const picker = node('dialog', '', 'me-dialog');
  picker.setAttribute('aria-label', 'Choose a map or waypoint file');
  document.body.append(picker);
  let pickerRequest = 0, mapRequest = 0, routeRequest = 0;
  let rootPromise;
  function getRoots() {
    rootPromise ??= get('/api/map-editor/roots').catch(error => { rootPromise = null; throw error; });
    return rootPromise;
  }

  function closeButton(dialog) {
    const button = node('button', 'Close', 'hbtn');
    button.type = 'button';
    button.onclick = () => dialog.close();
    return button;
  }

  const actionHelpDialog = node('dialog', '', 'me-dialog me-action-help');
  actionHelpDialog.setAttribute('aria-labelledby', 'me-action-help-title');
  actionHelpDialog.innerHTML = `
    <h2 id="me-action-help-title"></h2>
    <p id="me-action-help-description"></p>
    <h3>使用例</h3>
    <p id="me-action-help-usage"></p>
    <pre><code id="me-action-help-example"></code></pre>
    <pre aria-label="再開コマンド" hidden><code id="me-action-help-command"></code></pre>`;
  const closeActionHelp = closeButton(actionHelpDialog);
  closeActionHelp.textContent = '閉じる';
  closeActionHelp.autofocus = true;
  actionHelpDialog.append(closeActionHelp);
  document.body.append(actionHelpDialog);

  const speechTagDialog = node('dialog', '', 'me-dialog me-speech-tags');
  speechTagDialog.setAttribute('aria-labelledby', 'me-speech-tags-title');
  document.body.append(speechTagDialog);
  let speechTagsPromise;

  function tagSelect(choices) {
    const select = node('select');
    for (const [value, label] of choices) {
      const option = node('option', label);
      option.value = value;
      select.append(option);
    }
    return select;
  }

  function tagField(label, input) {
    const field = node('label', label);
    field.append(input);
    return field;
  }

  function speechTagParameters(kind, directions, container, update) {
    const duringSpeech = ['', '発話中'];
    const hold = ['hold', '維持'];
    const timed = ['duration', '秒数を指定'];
    const strength = ['strength', '強さを指定'];
    const modes = {
      expression: [duringSpeech, timed, hold],
      battery: [['', '表示を維持'], timed, ['toggle', '表示を切り替え']],
      sparkle: [duringSpeech, strength, timed, hold],
      blush: [['', '頬の赤みを維持（強さ0.5）'], timed],
      look: [...Object.entries(directions), ['coordinates', '座標を指定']],
    };
    const values = node('div', '', 'me-speech-tag-values');
    const mode = modes[kind] ? tagSelect(modes[kind]) : null;
    const number = (label, value, min, max, step = 'any') => {
      const field = node('input');
      field.type = 'number';
      field.required = true;
      field.step = step;
      if (min !== undefined) field.min = String(min);
      if (max !== undefined) field.max = String(max);
      field.value = String(value);
      values.append(tagField(label, field));
      return field;
    };
    let parameter;
    function render() {
      values.replaceChildren();
      if (kind === 'humor') {
        const amount = number('ユーモア（0〜1）', 0.5, 0, 1, '0.01');
        parameter = () => String(amount.valueAsNumber);
      } else if (mode?.value === 'coordinates') {
        const x = number('X', 960, 0, 1920);
        const y = number('Y', 540, 0, 1080);
        parameter = () => x.valueAsNumber + ',' + y.valueAsNumber;
      } else if (mode?.value === 'duration') {
        const seconds = number('秒数', 3, kind === 'sparkle' ? 1.1 : 0.1, undefined, '0.1');
        parameter = () => String(seconds.valueAsNumber);
      } else if (mode?.value === 'strength') {
        const amount = number('強さ（0〜1）', 0.8, 0, 1, '0.01');
        parameter = () => String(amount.valueAsNumber);
      } else {
        parameter = () => mode?.value || '';
      }
    }
    container.replaceChildren(...(mode ? [tagField(kind === 'look' ? '方向' : '適用方法', mode)] : []), values);
    if (mode) mode.onchange = () => { render(); update(); };
    values.oninput = update;
    render();
    return () => parameter();
  }

  async function editSpeechTag(input) {
    const start = input.selectionStart;
    const end = input.selectionEnd;
    const title = node('h2', '表情タグを挿入');
    title.id = 'me-speech-tags-title';
    const feedback = node('p', 'タグを取得しています…');
    feedback.setAttribute('role', 'status');
    const close = closeButton(speechTagDialog);
    close.textContent = '閉じる';
    speechTagDialog.replaceChildren(title, feedback, close);
    speechTagDialog.showModal();
    try {
      speechTagsPromise ??= get('/api/map-editor/speech-tags').catch(error => { speechTagsPromise = null; throw error; });
      const {groups, directions} = await speechTagsPromise;
      if (!speechTagDialog.open || !input.isConnected) return;
      const selection = node('select');
      const kinds = new Map();
      for (const {label, tags} of groups) {
        const group = node('optgroup');
        group.label = label;
        for (const {tag, label: name, kind} of tags) {
          const option = node('option', name + ' [' + tag + ']');
          option.value = tag;
          group.append(option);
          kinds.set(tag, kind);
        }
        selection.append(group);
      }
      selection.value = 'happy';
      const parameters = node('div', '', 'me-speech-tag-parameters');
      const preview = node('output');
      preview.setAttribute('aria-label', '挿入するタグ');
      const form = node('form');
      const actions = node('div', '', 'me-actions');
      const insert = node('button', '挿入', 'hbtn');
      insert.type = 'submit';
      actions.append(insert, close);
      let parameter = () => '';
      function tagText() {
        const value = parameter();
        return '[' + selection.value + (value ? ':' + value : '') + ']';
      }
      function update() { preview.textContent = tagText(); }
      function render() {
        parameter = speechTagParameters(kinds.get(selection.value), directions, parameters, update);
        update();
      }
      selection.onchange = render;
      form.onsubmit = event => {
        event.preventDefault();
        if (!input.isConnected) return speechTagDialog.close();
        input.setRangeText(tagText(), start, end, 'end');
        input.dispatchEvent(new Event('change', {bubbles: true}));
        speechTagDialog.close();
        input.focus({preventScroll: true});
      };
      form.append(tagField('タグ', selection), parameters, preview, actions);
      speechTagDialog.replaceChildren(title, form);
      render();
      selection.focus();
    } catch {
      feedback.textContent = '表情タグの一覧を取得できませんでした。';
    }
  }

  async function loadMapAssets(path, expectedLayer) {
    const map = await get('/api/map-editor/map', path);
    const layer = map.semantic ? 'semantic' : 'map';
    if (expectedLayer && layer !== expectedLayer) {
      throw Error(expectedLayer === 'semantic' ? 'Choose an indexed PGM with its road semantic JSON.' : 'The base map is no longer an occupancy map.');
    }
    const image = new Image();
    const preview = map.semantic ? '/api/map-editor/semantic-preview' : '/api/files/preview';
    image.src = preview + '?' + new URLSearchParams({
      path: map.semantic?.palette_path || map.image, revision: map.image_revision,
    });
    try {
      await image.decode();
    } catch (error) {
      throw Error(map.semantic ? 'Could not render the indexed PGM with its JSON palette.' : 'Could not display this PGM.');
    }
    let texture = null;
    let warning = map.texture_error || '';
    if (map.texture) {
      const textureMap = {...map, path: map.texture.path, image: map.texture.path,
        image_revision: map.texture.revision, revision: map.texture.revision,
        semantic: null, editable: false, width: map.texture.width, height: map.texture.height};
      const textureImage = new Image();
      textureImage.src = '/api/map-editor/texture-preview?' + new URLSearchParams({
        path: map.semantic.palette_path, revision: map.revision,
      });
      try {
        await textureImage.decode();
        texture = {map: textureMap, image: textureImage, tiles: new Map()};
      } catch (error) {
        warning = 'The texture image could not be loaded. Continuing with the indexed PGM.';
      }
    }
    return {layer, raster: {map, image, tiles: new Map()}, texture, warning};
  }

  function showLayer(layer) {
    state.layers[layer].visible = true;
    page.querySelector('[data-layer="' + layer + '"]').checked = true;
  }

  async function openMap(path, requireSemantic = false, onError) {
    const request = ++mapRequest;
    status('Loading map…');
    try {
      const {layer, raster, texture, warning} = await loadMapAssets(path, requireSemantic ? 'semantic' : null);
      if (request !== mapRequest) return false;
      const {map} = raster;
      const replacesBase = layer === 'map' && state.rasters.map && state.rasters.map.map.revision !== map.revision;
      const mapEdits = replacesBase && (drawingDirty() || landmarksDirty());
      const costEdits = state.costStrokes.length && (layer === 'semantic' || !state.rasters.semantic);
      if ((mapEdits || costEdits) && !confirm('Discard unsaved map edits before opening this map?')) {
        status('');
        return false;
      }
      if (replacesBase) {
        state.strokes = state.savedStrokes = [];
        state.landmarks = state.savedLandmarks = [];
        state.undo.length = state.redo.length = 0;
      }
      state.rasters[layer] = raster;
      showLayer(layer);
      if (layer === 'semantic') {
        state.rasters.texture = texture;
        if (texture) showLayer('texture');
        initCostmap(map);
      } else if (state.rasters.semantic) {
        state.inflation.occupied_thresh = map.occupied_thresh ?? costDefaults.occupied_thresh;
        resetCostmapControls();
        scheduleCostmap(0);
      } else {
        initCostmap(map);
      }
      state.view = null;
      if (layer === 'map') setMode('select');
      else el('me-layer-panel').open = true;
      fit();
      render();
      const autoLoaded = layer === 'map' && !state.landmarks.length ? await openAssociatedLandmarks(true) : 0;
      recordRecent({[layer]: map.semantic?.palette_path || map.path});
      status(warning || (autoLoaded ? 'Loaded ' + autoLoaded + ' landmarks from ' + basename(map.path).replace(/\.ya?ml$/i, '') + '.landmarks.json.' : ''), Boolean(warning));
      return true;
    } catch (error) {
      if (request === mapRequest) {
        const message = error.message || 'Could not display this PGM.';
        status(message, true);
        onError?.(message);
      }
      return false;
    }
  }

  const reservedClasses = new Set(['unknown', 'wall', 'floor']);
  function costStatus(message, phase) {
    const box = el('me-cost-status');
    box.textContent = message;
    if (!phase) return;
    const status = el('me-cost-state');
    const source = state.rasters.semantic ? (state.rasters.map ? 'Base + Semantic' : 'Semantic map') : 'Base map';
    status.dataset.state = phase;
    status.textContent = {idle: 'Open a map', busy: 'Computing…', ready: 'Ready · ' + source, error: 'Error'}[phase];
    const failure = el('me-cost-error');
    failure.hidden = phase !== 'error';
    failure.textContent = phase === 'error' ? message : '';
    renderCostmapSwitch();
  }

  function renderCostmapSwitch() {
    const control = el('me-cost-switch');
    const visible = costLayers.some(layerVisible);
    control.disabled = !state.costToken;
    control.setAttribute('aria-checked', String(visible));
    control.firstElementChild.textContent = visible ? 'ON' : 'OFF';
  }

  function costClass(id) {
    return state.classLabels.find(item => String(item.id) === String(id));
  }

  function syncCostPaint() {
    const swatch = el('me-cost-swatch');
    swatch.style.backgroundColor = 'rgb(' + state.costPaint.color.join(',') + ')';
    const value = el('me-cost-value');
    if (document.activeElement !== value) value.value = state.costPaint.value;
    const picker = el('me-cost-class-select');
    if (document.activeElement !== picker) picker.value = state.costPaint.id == null ? '' : String(state.costPaint.id);
  }

  function renderCostClasses() {
    const table = el('me-cost-classes');
    table.replaceChildren();
    const rows = state.classLabels.filter(item => !reservedClasses.has(String(item.name).toLowerCase()));
    if (!rows.length) {
      table.append(node('p', 'This road map has no editable semantic classes.', 'me-hint'));
    } else {
      const head = node('div', '', 'me-cost-row me-cost-head');
      head.append(node('span', 'Class'), node('span', 'Global'), node('span', 'Local'));
      table.append(head);
      for (const item of rows) {
        const row = node('div', '', 'me-cost-row');
        const label = node('label');
        const swatch = node('span', '', 'me-legend-swatch');
        swatch.style.backgroundColor = 'rgb(' + item.rgb.join(',') + ')';
        label.append(swatch, node('span', item.name));
        row.append(label);
        for (const key of ['global_cost', 'local_cost']) {
          const input = node('input');
          input.type = 'number';
          input.min = '0';
          input.max = '100';
          input.step = '1';
          input.value = state.classCosts[item.id]?.[key] ?? item[key];
          input.setAttribute('aria-label', item.name + ' ' + key.replace('_', ' '));
          input.onchange = () => {
            const value = Math.max(0, Math.min(100, Math.round(Number(input.value))));
            if (!Number.isFinite(value)) {
              input.value = state.classCosts[item.id]?.[key] ?? item[key];
              return;
            }
            input.value = value;
            state.classCosts[item.id] ??= {global_cost: item.global_cost, local_cost: item.local_cost};
            state.classCosts[item.id][key] = value;
            if (state.costPaint.id === item.id) {
              state.costPaint.value = Math.max(state.classCosts[item.id].global_cost,
                state.classCosts[item.id].local_cost);
              syncCostPaint();
            }
            scheduleCostmap();
          };
          row.append(input);
        }
        table.append(row);
      }
    }
    const picker = el('me-cost-class-select');
    picker.replaceChildren(node('option', 'Custom value'));
    picker.firstChild.value = '';
    for (const item of rows) {
      const option = node('option', item.name + (maxCost(item) ? ' · ' + maxCost(item) : ''));
      option.value = String(item.id);
      picker.append(option);
    }
    picker.onchange = () => {
      if (picker.value === '') {
        state.costPaint.id = null;
        syncCostPaint();
        return;
      }
      const item = costClass(Number(picker.value));
      state.costPaint.id = item.id;
      state.costPaint.value = maxCost(item);
      state.costPaint.color = item.rgb.slice();
      syncCostPaint();
    };
    syncCostPaint();
  }

  function maxCost(item) {
    const costs = state.classCosts[item.id];
    return Math.max(costs?.global_cost ?? item.global_cost, costs?.local_cost ?? item.local_cost);
  }

  function resetCostmapControls() {
    for (const [id, key] of [['me-inflation-radius', 'inflation_radius'],
      ['me-inflation-scaling', 'cost_scaling'], ['me-inflation-inscribed', 'inscribed_radius'],
      ['me-inflation-occupied', 'occupied_thresh']]) {
      el(id).value = state.inflation[key];
    }
    el('me-cost-combine').value = state.combine;
    renderCostClasses();
  }

  function initCostmap(map) {
    clearCostmap();
    state.classLabels = map.semantic?.labels || [];
    state.classCosts = Object.fromEntries(state.classLabels.map(item => [item.id, {
      global_cost: item.global_cost, local_cost: item.local_cost,
    }]));
    resetInflationSettings();
    state.combine = 'max';
    const first = state.classLabels.find(item => !reservedClasses.has(String(item.name).toLowerCase()) &&
      Math.max(item.global_cost, item.local_cost) > 0);
    state.costPaint = first
      ? {id: first.id, value: Math.max(first.global_cost, first.local_cost), color: first.rgb.slice()}
      : {id: null, value: 50, color: [255, 80, 40]};
    resetCostmapControls();
    scheduleCostmap(0);
  }

  function resetInflationSettings() {
    const occupied = state.rasters.map?.map.occupied_thresh;
    state.inflation = {...costDefaults, occupied_thresh: occupied ?? costDefaults.occupied_thresh};
  }

  function clearCostmap() {
    state.costRequest++;
    clearTimeout(state.costTimer);
    state.costToken = '';
    state.generatedPath = null;
    state.showGeneratedPath = false;
    state.rasters.costmap = null;
    state.rasters.inflation = null;
    state.classLabels = [];
    state.classCosts = {};
    state.costStrokes = [];
    costStatus('', 'idle');
  }

  function scheduleCostmap(delay = 220) {
    if (!state.map) return;
    clearTimeout(state.costTimer);
    const request = ++state.costRequest;
    state.costToken = '';
    state.generatedPath = null;
    state.showGeneratedPath = false;
    el('me-generate-path').disabled = true;
    costStatus('Preparing offline cost map…', 'busy');
    state.costTimer = setTimeout(() => prepareCostmap(request), delay);
  }

  async function loadCostmapRaster(kind, map, token) {
    const image = new Image();
    image.src = '/api/map-editor/costmap-preview?' + new URLSearchParams({token, kind});
    try {
      await image.decode();
    } catch (error) {
      throw Error('Could not render the ' + kind + ' layer.');
    }
    const rasterMap = {...map, path: token, image: token, image_revision: token,
      revision: token, semantic: null, editable: false};
    return {map: rasterMap, image, tiles: new Map()};
  }

  async function prepareCostmap(request) {
    const semantic = state.rasters.semantic?.map;
    const base = state.rasters.map?.map;
    const display = semantic || base;
    if (!display) return;
    try {
      const result = await post('costmap', {
        path: semantic?.semantic.palette_path, revision: semantic?.revision,
        base: base ? {path: base.path, revision: base.revision, strokes: state.strokes} : null,
        labels: state.classCosts, inflation: state.inflation, strokes: state.costStrokes,
      });
      if (request !== state.costRequest) return;
      const [costmap, inflation] = await Promise.all([
        loadCostmapRaster('costmap', display, result.token),
        loadCostmapRaster('inflation', {...display, ...result.planning_grid}, result.token),
      ]);
      if (request !== state.costRequest) return;
      state.costToken = result.token;
      state.rasters.costmap = costmap;
      state.rasters.inflation = inflation;
      const stats = result.stats;
      costStatus(stats.cost_cells.toLocaleString() + ' cost cells · ' +
        stats.lethal_cells.toLocaleString() + ' lethal · inflation max ' + stats.inflation_max, 'ready');
      renderMapLayers();
      render();
      draw();
    } catch (error) {
      if (request === state.costRequest) costStatus(error.message, 'error');
    }
  }

  function renderMapLayers() {
    const base = state.rasters.map?.map;
    const semantic = state.rasters.semantic?.map;
    const texture = state.rasters.texture?.map;
    const label = map => basename(map.path) + (map.semantic ? ' · Road Semantic' : '') +
      ' · ' + map.width + ' × ' + map.height + ' px';
    el('me-empty').hidden = Boolean(state.map);
    const mapLabel = state.map ? label(state.map) + (texture ? ' · Texture Image' : '') : 'No map';
    el('me-map-label').textContent = mapLabel;
    el('me-map-label').title = mapLabel;
    el('me-semantic-label').hidden = !(base && semantic);
    if (base && semantic) {
      el('me-semantic-label').textContent = label(semantic);
      el('me-semantic-label').title = label(semantic);
    }
    el('me-remove-semantic').hidden = !semantic;
    for (const [key, available] of [['map', base], ['semantic', semantic], ['texture', texture],
      ['costmap', state.rasters.costmap], ['inflation', state.rasters.inflation]]) {
      page.querySelector('[data-layer="' + key + '"]').disabled = !available;
      page.querySelector('[data-opacity="' + key + '"]').disabled = !available;
    }
    const legend = el('me-semantic-legend');
    const items = (semantic?.semantic.legend || []).map(({name, rgb}) => {
      const item = node('li');
      const swatch = node('span', '', 'me-legend-swatch');
      swatch.style.backgroundColor = 'rgb(' + rgb.join(',') + ')';
      swatch.setAttribute('aria-hidden', 'true');
      item.append(swatch, name.replaceAll('_', ' '));
      return item;
    });
    legend.replaceChildren(...items);
    legend.hidden = !items.length;
  }

  async function openRoute(path, onError) {
    if (!replaceAllowed()) return false;
    const request = ++routeRequest;
    const previous = JSON.stringify(state.route);
    const previousDraft = JSON.stringify(state.draft);
    status('Loading waypoints…');
    try {
      const {document, path: resolved} = await get('/api/map-editor/waypoints', path);
      if (request !== routeRequest || ((JSON.stringify(state.route) !== previous ||
          JSON.stringify(state.draft) !== previousDraft) && !replaceAllowed())) return false;
      setRoute(document, resolved);
      recordRecent({route: resolved});
      status('');
      return true;
    } catch (error) {
      if (request === routeRequest) {
        status(error.message, true);
        onError?.(error.message);
      }
      return false;
    }
  }

  const recentKey = 'sirius-map-editor-recent-v1';
  const recentTabs = {workspaces: 'Workspaces', maps: 'Maps', waypoints: 'Waypoints'};
  const workspaceFiles = {map: 'Map', route: 'Waypoints', semantic: 'Road layer'};
  const recentTime = new Intl.DateTimeFormat(undefined, {month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit'});
  const isRecentPath = path => typeof path === 'string' && path.startsWith('/');

  function recentIcon(name) {
    const paths = {
      history: 'M3 12a9 9 0 1 0 2-5.7L3 9m0-5v5h5m4-2v5l3 2',
      workspaces: 'm12 3 9 5-9 5-9-5zm-9 9 9 5 9-5m-18 4 9 5 9-5',
      maps: 'm3 6 6-3 6 3 6-3v15l-6 3-6-3-6 3zm6-3v15m6-12v15',
      waypoints: 'M6 18a2 2 0 1 0 0 .01Zm14-12a2 2 0 1 0 0 .01ZM6 16c0-6 12-1 12-8',
      arrow: 'M5 12h13m-5-5 5 5-5 5',
    };
    return `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="${paths[name]}"/></svg>`;
  }

  function readRecent() {
    let saved;
    try { saved = JSON.parse(localStorage.getItem(recentKey)); } catch (error) { /* storage is optional */ }
    const entries = (category, valid) => Array.isArray(saved?.[category])
      ? saved[category].filter(item => item && Number.isFinite(item.at) && Math.abs(item.at) <= 8.64e15 && valid(item)).slice(0, 24) : [];
    return {
      workspaces: entries('workspaces', item =>
        Object.keys(workspaceFiles).filter(key => isRecentPath(item[key])).length >= 2 &&
        Object.keys(workspaceFiles).every(key => item[key] === '' || isRecentPath(item[key]))),
      maps: entries('maps', item => isRecentPath(item.path) && ['map', 'semantic'].includes(item.layer)),
      waypoints: entries('waypoints', item => isRecentPath(item.path)),
    };
  }

  let recent = readRecent();
  function recordRecent(files = {}) {
    // Re-read storage so another open Launcher tab can add to the same history.
    if (recentStorage) recent = readRecent();
    const now = Date.now();
    const add = (category, item, same) => {
      recent[category] = [{...item, at: now}, ...recent[category].filter(entry => !same(entry))].slice(0, 24);
    };
    for (const layer of ['map', 'semantic']) {
      const path = files[layer];
      if (isRecentPath(path)) add('maps', {path, layer}, item => item.path === path && item.layer === layer);
    }
    if (isRecentPath(files.route)) {
      add('waypoints', {path: files.route}, item => item.path === files.route);
    }
    const workspace = {
      map: state.rasters.map?.map.path || '',
      semantic: state.rasters.semantic?.map.semantic.palette_path || '',
      route: state.path || '',
    };
    if (Object.values(workspace).filter(Boolean).length >= 2) {
      add('workspaces', workspace, item => Object.keys(workspace).every(key => item[key] === workspace[key]));
    }
    try {
      localStorage.setItem(recentKey, JSON.stringify(recent));
      recentStorage = true;
    } catch (error) {
      recentStorage = false;
    }
  }
  let recentStorage = true;

  async function restoreWorkspace(entry, onError) {
    if ((routeDirty() || draftDirty() || drawingDirty() || landmarksDirty() || state.costStrokes.length) &&
        !confirm('Discard unsaved map and waypoint edits and restore this workspace?')) return false;
    const mapVersion = ++mapRequest, routeVersion = ++routeRequest;
    try {
      // Load the whole set before replacing the current workspace.
      const [base, road, route] = await Promise.all([
        entry.map ? loadMapAssets(entry.map, 'map') : null,
        entry.semantic ? loadMapAssets(entry.semantic, 'semantic') : null,
        entry.route ? get('/api/map-editor/waypoints', entry.route) : null,
      ]);
      if (mapVersion !== mapRequest || routeVersion !== routeRequest) return false;
      state.rasters.map = base?.raster || null;
      state.rasters.semantic = road?.raster || null;
      state.rasters.texture = road?.texture || null;
      for (const layer of ['map', 'semantic', 'texture']) {
        if (state.rasters[layer]) showLayer(layer);
      }
      if (road) el('me-layer-panel').open = true;
      state.strokes = state.savedStrokes = [];
      state.landmarks = state.savedLandmarks = [];
      state.view = null;
      setRoute(route?.document || null, route?.path || '', false);
      initCostmap(road?.raster.map || base.raster.map);
      fit();
      render();
      recordRecent({map: base?.raster.map.path, semantic: road?.raster.map.semantic.palette_path, route: route?.path});
      status(road?.warning || 'Workspace restored.', Boolean(road?.warning));
      return true;
    } catch (error) {
      onError(error.message || 'Could not restore the workspace.');
      return false;
    }
  }

  const recentDialog = node('dialog', '', 'me-dialog me-recent-dialog');
  recentDialog.setAttribute('aria-labelledby', 'me-recent-title');
  recentDialog.innerHTML = `
    <div class="me-recent-head">
      <div class="me-recent-title"><span class="me-recent-icon">${recentIcon('history')}</span><h2 id="me-recent-title">Recent</h2></div>
      <div class="me-recent-tabs" role="tablist" aria-label="Recent items">
        ${Object.entries(recentTabs).map(([key, label]) =>
          `<button type="button" id="me-recent-${key}" role="tab" aria-selected="false" aria-controls="me-recent-items" data-recent-tab="${key}">${label}</button>`).join('')}
      </div>
    </div>
    <div class="me-recent-items" id="me-recent-items" role="tabpanel"></div>
    <p class="me-recent-message" role="status" aria-live="polite"></p>
    <div class="me-recent-footer"><span>History in this browser</span></div>`;
  const recentClose = closeButton(recentDialog);
  recentDialog.querySelector('.me-recent-footer').append(recentClose);
  document.body.append(recentDialog);
  const recentItems = el('me-recent-items');
  const recentMessage = recentDialog.querySelector('.me-recent-message');
  const recentButtons = [...recentDialog.querySelectorAll('[role=tab]')];
  let recentTab = 'workspaces', restoringRecent = false;

  function renderRecent(tab) {
    recentTab = tab;
    recentMessage.textContent = '';
    recentItems.setAttribute('aria-labelledby', 'me-recent-' + tab);
    for (const button of recentButtons) {
      const selected = button.dataset.recentTab === tab;
      button.setAttribute('aria-selected', String(selected));
      button.tabIndex = selected ? 0 : -1;
    }
    const items = recent[tab];
    const workspace = tab === 'workspaces';
    recentItems.replaceChildren(...items.map(item => {
      const card = node('article', '', 'me-recent-card');
      const icon = node('span', '', 'me-recent-icon');
      icon.innerHTML = recentIcon(tab);
      const detail = node('div', '', 'me-recent-detail');
      const primary = workspace ? item.map || item.route || item.semantic : item.path;
      const shortName = basename(primary);
      const title = workspace && /^map\.ya?ml$/i.test(shortName) ? basename(primary.slice(0, -shortName.length - 1)) : shortName;
      const heading = node('h3', workspace ? title.replace(/\.(?:ya?ml|json)$/i, '') : title);
      heading.title = primary;
      const time = node('time', recentTime.format(item.at));
      time.dateTime = new Date(item.at).toISOString();
      const files = node('dl', '', 'me-recent-files');
      if (workspace) {
        for (const [key, label] of Object.entries(workspaceFiles)) {
          if (!item[key]) continue;
          const file = node('dd', basename(item[key]));
          file.title = item[key];
          files.append(node('dt', label), file);
        }
      } else {
        const type = tab === 'waypoints' ? 'Waypoints YAML' : item.layer === 'semantic' ? 'Road semantic layer' : 'Occupancy map';
        files.append(node('dt', 'Type'), node('dd', type));
      }
      detail.append(heading, time, files);
      const action = node('button', '', 'hbtn me-recent-action');
      action.type = 'button';
      const label = workspace ? 'Restore' : 'Open';
      action.append(node('span', label));
      action.insertAdjacentHTML('beforeend', recentIcon('arrow'));
      action.setAttribute('aria-label', label + ' ' + heading.textContent);
      action.onclick = () => openRecentItem(tab, item);
      card.append(icon, detail, action);
      return card;
    }));
    recentItems.scrollTop = 0;
    if (!items.length) {
      recentItems.append(node('p', {
        workspaces: 'Open a map with waypoints or a road layer to add a workspace here.',
        maps: 'Recently opened maps will appear here.',
        waypoints: 'Recently opened waypoints will appear here.',
      }[tab], 'me-recent-empty'));
    }
  }

  async function openRecentItem(tab, item) {
    if (restoringRecent) return;
    restoringRecent = true;
    const controls = [...recentDialog.querySelectorAll('button')];
    controls.forEach(button => { button.disabled = true; });
    recentItems.setAttribute('aria-busy', 'true');
    recentMessage.classList.remove('error');
    recentMessage.textContent = 'Loading…';
    const onError = message => {
      recentMessage.textContent = message;
      recentMessage.classList.add('error');
    };
    try {
      const opened = tab === 'workspaces' ? await restoreWorkspace(item, onError)
        : tab === 'maps' ? await openMap(item.path, item.layer === 'semantic', onError)
          : await openRoute(item.path, onError);
      if (opened) recentDialog.close();
      if (!recentMessage.classList.contains('error')) recentMessage.textContent = '';
    } finally {
      recentItems.setAttribute('aria-busy', 'false');
      controls.forEach(button => { button.disabled = false; });
      restoringRecent = false;
    }
  }

  for (const [index, button] of recentButtons.entries()) {
    button.onclick = () => renderRecent(button.dataset.recentTab);
    button.onkeydown = event => {
      const offset = event.key === 'ArrowLeft' ? -1 : event.key === 'ArrowRight' ? 1 : 0;
      if (!offset) return;
      event.preventDefault();
      const target = recentButtons[(index + offset + recentButtons.length) % recentButtons.length];
      renderRecent(target.dataset.recentTab);
      target.focus();
    };
  }
  recentDialog.addEventListener('cancel', event => { if (restoringRecent) event.preventDefault(); });
  el('me-recent').onclick = () => {
    if (state.drag) return;
    if (recentStorage) recent = readRecent();
    renderRecent(recent[recentTab].length ? recentTab :
      Object.keys(recentTabs).find(tab => recent[tab].length) || recentTab);
    recentDialog.showModal();
    el('me-recent-' + recentTab).focus();
  };

  async function changeMapName(path, roots) {
    const name = path.slice(roots.maps.length + 1, -'.yaml'.length);
    const parts = name.split('/');
    // Keep the existing waypoint file at the root when the map was moved into its own folder.
    const useShortName = parts.length === 2 && parts[0] === parts[1];
    const [map, ...folders] = await Promise.all([
      get('/api/map-editor/map', path),
      ...(useShortName ? [get('/api/files/list', roots.maps), get('/api/files/list', roots.waypoints)] : []),
    ]);
    if (map.semantic) throw Error('Choose an occupancy map YAML for change_map.');
    if (useShortName) {
      const [maps, waypoints] = folders;
      const filename = parts[0] + '.yaml';
      const hasYaml = folder => folder.entries.some(item => !item.directory && item.name === filename);
      if (!maps.truncated && !hasYaml(maps) && hasYaml(waypoints)) return parts[0];
    }
    return name;
  }

  async function pick(kind, path, selectMap) {
    const request = ++pickerRequest;
    const isMap = kind !== 'route';
    const changeMap = kind === 'change-map';
    const heading = node('h2', {map: 'Open Map', semantic: 'Open Semantic Map', route: 'Open Waypoints',
      'change-map': 'Choose Map for change_map'}[kind]);
    const location = node('p', 'Loading…', 'muted');
    const controls = node('div', '', 'me-actions');
    const search = node('input');
    search.type = 'search';
    search.placeholder = 'Filter by name';
    search.setAttribute('aria-label', 'Filter by filename');
    const list = node('div', '', 'me-picker-list');
    picker.replaceChildren(heading, location, controls, search, list, closeButton(picker));
    picker.setAttribute('aria-label', changeMap ? 'Choose a map for change_map' : 'Choose a map or waypoint file');
    if (!picker.open) picker.showModal();
    try {
      const roots = await getRoots();
      const allowed = changeMap ? [roots.maps] : isMap ? [roots.maps, roots.archive] : [roots.waypoints];
      const within = candidate => allowed.some(root => candidate === root || candidate?.startsWith(root + '/'));
      const browse = folder => pick(kind, folder, selectMap);
      const data = await get('/api/files/list', path ?? (kind === 'semantic' && roots.semantic ? roots.semantic : allowed[0]));
      if (request !== pickerRequest || !picker.open) return;
      if (!within(data.path)) throw Error('Choose a folder under Map & Waypoint.');
      location.textContent = data.path;
      function addPickerButton(label, action) {
        const button = node('button', label, 'hbtn');
        button.type = 'button';
        button.onclick = action;
        controls.append(button);
      }
      if (isMap) {
        addPickerButton('Maps', () => browse(roots.maps));
        if (!changeMap) {
          if (roots.semantic) addPickerButton('Road Semantic Maps', () => browse(roots.semantic));
          addPickerButton('Archive', () => browse(roots.archive));
        }
      }
      if (within(data.parent)) addPickerButton('Parent Folder', () => browse(data.parent));
      const names = new Set(data.entries.filter(item => !item.directory).map(item => item.name.toLowerCase()));
      const items = data.entries.filter(item => {
        if (item.directory) return true;
        if (changeMap) return item.name.endsWith('.yaml');
        if (/\.ya?ml$/i.test(item.name)) return true;
        if (!isMap) return false;
        return /\.pgm$/i.test(item.name) ||
          (/\.json$/i.test(item.name) && names.has(item.name.toLowerCase().replace(/\.json$/, '.pgm')));
      });
      function showItems() {
        const filter = search.value.trim().toLocaleLowerCase();
        const content = document.createDocumentFragment();
        for (const item of items) {
          if (!item.name.toLocaleLowerCase().includes(filter)) continue;
          const button = node('button', (item.directory ? '▰ ' : '') + item.name, 'me-picker-item');
          button.type = 'button';
          button.onclick = async () => {
            if (item.directory) return browse(item.path);
            if (changeMap) {
              const selection = ++pickerRequest;
              location.textContent = 'Checking map…';
              try {
                const value = await changeMapName(item.path, roots);
                if (selection !== pickerRequest || !picker.open) return;
                selectMap(value);
                picker.close();
              } catch (error) {
                if (selection === pickerRequest && picker.open) location.textContent = error.message;
              }
              return;
            }
            picker.close();
            if (isMap) openMap(item.path, kind === 'semantic');
            else openRoute(item.path);
          };
          content.append(button);
        }
        if (!content.childNodes.length) content.append(node('p', 'No matching files.', 'muted'));
        list.replaceChildren(content);
      }
      search.oninput = showItems;
      showItems();
    } catch (error) {
      if (request === pickerRequest) location.textContent = error.message;
    }
  }

  const save = node('dialog', '', 'me-dialog me-export-dialog');
  save.setAttribute('aria-label', 'Export map editor files');
  const form = node('form');
  const exportIcon = key => `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><use href="/static/file-entry-icons.svg#${key}"/></svg>`;
  form.innerHTML = `
    <h2>Export</h2>
    <label class="me-save-name">File type<select name="kind">
      <option value="route">Waypoints YAML</option>
      <option value="map">Edited PGM + map YAML</option>
      <option value="cost">Cost Map PGM + YAML (Nav2 raw)</option>
      <option value="landmarks">Landmarks JSON</option>
    </select></label>
    <div class="me-export-destination">
      <div class="me-export-folder-header">
        <div class="me-export-path">
          <strong>Save to</strong>
          <p id="me-export-location" aria-live="polite">Loading…</p>
        </div>
        <div class="me-actions me-export-tools">
          <button type="button" class="hbtn" id="me-export-parent" aria-label="Parent folder" title="Parent folder" disabled>${exportIcon('up')}Up</button>
          <button type="button" class="hbtn" id="me-export-new-folder" disabled>${exportIcon('add-folder')}New Folder</button>
        </div>
      </div>
      <div class="me-export-list-head" aria-hidden="true"><span>Name</span><span>Type</span></div>
      <ul class="me-export-entries" id="me-export-folders" aria-label="Folder contents"></ul>
      <div class="me-export-new-folder" id="me-export-create" hidden>
        <label class="me-save-name">Folder name<input name="folderName" maxlength="240"></label>
        <div class="me-actions">
          <button type="button" class="hbtn" id="me-export-cancel-folder">Cancel</button>
          <button type="button" class="primary-button" id="me-export-create-folder">Create Folder</button>
        </div>
      </div>
    </div>
    <label class="me-save-name">File name<input name="name" required maxlength="240"></label>
    <p class="muted" id="me-export-output"></p>
    <p class="me-status error" id="me-export-error" role="alert"></p>
    <div class="me-actions me-export-footer"><button type="submit" class="primary-button" disabled>Save</button></div>`;
  const saveClose = closeButton(save);
  saveClose.textContent = 'Cancel';
  form.querySelector('.me-export-footer').prepend(saveClose);
  save.append(form);
  document.body.append(save);
  const saveButton = form.querySelector('button[type=submit]');
  const exportError = el('me-export-error');
  const folderList = el('me-export-folders');
  const newFolderButton = el('me-export-new-folder');
  const folderForm = el('me-export-create');
  const createFolderButton = el('me-export-create-folder');
  const parentFolder = el('me-export-parent');
  let saving = false, loadingFolders = false, exportFolderRequest = 0;
  let destination = null;
  const folderKind = () => form.elements.kind.value === 'route' ? 'waypoints' : 'maps';

  function exportName() {
    const name = form.elements.name.value.trim();
    if (!name) return '';
    if (form.elements.kind.value === 'route') return /\.ya?ml$/i.test(name) ? name : name + '.yaml';
    if (form.elements.kind.value === 'landmarks') return /\.json$/i.test(name) ? name : name + '.json';
    return name.replace(/\.(?:pgm|ya?ml)$/i, '');
  }

  function paintExportControls() {
    const editingFolder = !folderForm.hidden;
    const unavailable = saving || loadingFolders || !destination;
    saveButton.disabled = unavailable || editingFolder || !exportName();
    parentFolder.disabled = unavailable || editingFolder || !destination?.parent;
    newFolderButton.disabled = unavailable || editingFolder;
    for (const button of folderList.querySelectorAll('button')) button.disabled = unavailable || editingFolder;
    form.elements.kind.disabled = form.elements.name.disabled = saveClose.disabled = saving;
    form.elements.folderName.disabled = createFolderButton.disabled = el('me-export-cancel-folder').disabled = saving;
    const name = exportName();
    const pair = ['map', 'cost'].includes(form.elements.kind.value);
    el('me-export-output').textContent = name ? (pair ? name + '.pgm + ' + name + '.yaml' : name) : '';
  }

  function closeFolderForm() {
    folderForm.hidden = true;
    form.elements.folderName.value = '';
    paintExportControls();
  }

  function exportEntry(item, isFolder) {
    const row = node('li');
    const extension = /\.([a-z0-9]{1,8})$/i.exec(item.name)?.[1];
    const kind = form.elements.kind.value;
    const usesFileName = !isFolder && {
      route: /\.ya?ml$/i,
      map: /\.(?:pgm|yaml)$/,
      cost: /\.(?:pgm|yaml)$/,
      landmarks: /\.json$/i,
    }[kind].test(item.name);
    const content = node(isFolder || usesFileName ? 'button' : 'div', '', 'me-export-entry');
    const icon = node('span', '', 'file-entry-icon' + (isFolder ? ' file-entry-icon-folder' : ''));
    icon.innerHTML = exportIcon(isFolder ? 'folder' : 'file');
    const type = isFolder ? 'Folder' : extension?.toUpperCase() || 'File';
    content.append(icon, node('span', item.name, 'me-export-entry-name'),
      node('span', type, 'me-export-entry-type'));
    if (isFolder) {
      content.type = 'button';
      content.onclick = () => browseExportFolder(item.path);
      const arrow = node('span', '', 'me-export-entry-arrow');
      arrow.innerHTML = exportIcon('right');
      content.append(arrow);
    } else if (usesFileName) {
      content.type = 'button';
      content.setAttribute('aria-label', 'Use ' + item.name + ' as file name');
      content.onclick = () => {
        form.elements.name.value = item.name;
        exportError.textContent = '';
        paintExportControls();
      };
    }
    row.append(content);
    return row;
  }

  async function browseExportFolder(path) {
    const request = ++exportFolderRequest;
    const kind = folderKind();
    const location = el('me-export-location');
    const previous = destination;
    let error;
    loadingFolders = true;
    exportError.textContent = '';
    location.textContent = 'Loading…';
    folderList.setAttribute('aria-busy', 'true');
    paintExportControls();
    try {
      const query = new URLSearchParams({kind});
      if (path) query.set('path', path);
      const data = await get('/api/map-editor/export-folders?' + query);
      if (request === exportFolderRequest && save.open) destination = data;
    } catch (failure) {
      if (request === exportFolderRequest) {
        destination = previous;
        error = failure;
      }
    }
    if (request !== exportFolderRequest || !save.open) return;
    loadingFolders = false;
    const name = kind === 'maps' ? 'Maps' : 'Waypoints';
    const segments = destination?.path.slice(destination.root.length).split('/').filter(Boolean) || [];
    location.textContent = destination ? ['Map & Waypoint', name, ...segments].join(' / ') : 'No folder selected.';
    location.title = destination?.path || '';
    const folders = destination?.folders || [];
    const files = destination?.files || [];
    folderList.replaceChildren(...folders.map(item => exportEntry(item, true)),
      ...files.map(item => exportEntry(item, false)));
    folderList.setAttribute('aria-busy', 'false');
    if (destination && !folders.length && !files.length) folderList.append(node('li', 'This folder is empty.', 'me-export-list-note'));
    if (destination?.truncated) folderList.append(node('li', 'Only the first 5,000 entries were checked.', 'me-export-list-note'));
    folderList.scrollTop = 0;
    if (error) exportError.textContent = error.message;
    paintExportControls();
  }

  function setExportName() {
    const kind = form.elements.kind.value;
    const mapName = state.map ? basename(state.map.path).replace(/\.ya?ml$/i, '') : 'map';
    const routeName = state.path ? basename(state.path).replace(/\.ya?ml$/i, '') : 'waypoints';
    form.elements.name.value = {route: routeName + '-edit.yaml', map: mapName + '-edit',
      cost: mapName + '-costmap', landmarks: mapName + '.landmarks.json'}[kind];
    destination = null;
    folderList.replaceChildren();
    closeFolderForm();
    browseExportFolder();
  }

  save.addEventListener('cancel', event => { if (saving) event.preventDefault(); });
  save.addEventListener('close', () => { ++exportFolderRequest; });
  form.elements.kind.onchange = setExportName;
  form.elements.name.oninput = paintExportControls;
  parentFolder.onclick = () => browseExportFolder(destination.parent);
  newFolderButton.onclick = () => {
    folderForm.hidden = false;
    paintExportControls();
    form.elements.folderName.focus();
  };
  el('me-export-cancel-folder').onclick = () => {
    closeFolderForm();
    newFolderButton.focus();
  };
  createFolderButton.onclick = async () => {
    if (saving || loadingFolders || !destination) return;
    const name = form.elements.folderName.value.trim();
    if (!name) {
      exportError.textContent = 'Enter a folder name.';
      form.elements.folderName.focus();
      return;
    }
    saving = true;
    exportError.textContent = '';
    paintExportControls();
    try {
      const result = await post('export-folders', {kind: folderKind(), directory: destination.path, name});
      closeFolderForm();
      await browseExportFolder(result.path);
    } catch (error) {
      exportError.textContent = error.message;
    } finally {
      saving = false;
      paintExportControls();
      (folderForm.hidden ? form.elements.name : form.elements.folderName).focus();
    }
  };
  form.elements.folderName.onkeydown = event => {
    if (event.key !== 'Enter' || event.isComposing) return;
    event.preventDefault();
    createFolderButton.click();
  };

  function exportRouteDocument() {
    const document = structuredClone(state.route);
    if (formatOverride) document.format_version = state.format.version;
    document.waypoints = document.waypoints.map(row => {
      if (Object.hasOwn(state.format.format, 'angle_degrees') || Object.hasOwn(row, 'angle_degrees')) {
        row.angle_degrees = degrees(row.angle_radians);
      }
      const fields = Object.keys(state.format.format).filter(key => Object.hasOwn(row, key));
      return {...Object.fromEntries(fields.map(key => [key, row[key]])), ...row};
    });
    return document;
  }

  async function saveExport(endpoint, payload) {
    try {
      return await post(endpoint, payload);
    } catch (error) {
      if (!error.overwrite || !Array.isArray(error.existing)) throw error;
      const paths = error.existing.map(name => payload.directory + '/' + name);
      if (!confirm('Overwrite these existing files?\n\n' + paths.join('\n'))) return null;
      return post(endpoint, {...payload, overwrite: error.overwrite});
    }
  }

  form.onsubmit = async event => {
    event.preventDefault();
    if (saving || loadingFolders || !destination || !folderForm.hidden) return;
    const name = exportName();
    const kind = form.elements.kind.value;
    const directory = destination.path;
    if (!name) {
      exportError.textContent = 'Enter a file name.';
      return;
    }
    saving = true;
    paintExportControls();
    exportError.textContent = '';
    try {
      let result;
      let refreshError = '';
      if (kind === 'route') {
        if (draftDirty()) throw Error('Close this dialog and apply the waypoint changes first.');
        const document = exportRouteDocument();
        result = await saveExport('waypoints', {directory, name, document});
        if (!result) return;
        state.route = document;
        state.saved = JSON.stringify(document);
        state.path = result.path;
        recordRecent({route: result.path});
      } else if (kind === 'map') {
        const {path, image, revision} = state.map;
        const strokes = state.strokes;
        result = await saveExport('map', {directory, name, path, revision, strokes});
        if (!result) return;
        state.savedStrokes = strokes;
        if (result.path === path || result.image === image) {
          try {
            const {raster} = await loadMapAssets(path, 'map');
            state.rasters.map = raster;
            state.strokes = state.savedStrokes = [];
            state.undo.length = state.redo.length = 0;
            scheduleCostmap(0);
          } catch {
            refreshError = ' · Reopen the map to refresh the preview.';
          }
        }
      } else if (kind === 'cost') {
        if (!state.costToken) throw Error('Wait for the Nav2 cost map preview to finish first.');
        result = await saveExport('costmap-export', {directory, name, token: state.costToken});
        if (!result) return;
      } else {
        result = await saveExport('landmarks', {directory, name, document: landmarksDocument()});
        if (!result) return;
        state.savedLandmarks = state.landmarks;
      }
      save.close();
      render();
      status('Saved to ' + result.path + refreshError, Boolean(refreshError));
    } catch (error) {
      exportError.textContent = error.message;
    } finally {
      saving = false;
      paintExportControls();
    }
  };

  el('me-open-map').onclick = () => pick('map');
  el('me-open-semantic').onclick = () => pick('semantic');
  el('me-remove-semantic').onclick = () => {
    mapRequest++;
    state.rasters.semantic = null;
    state.rasters.texture = null;
    const base = state.rasters.map?.map;
    if (base) initCostmap(base);
    else clearCostmap();
    state.view = null;
    status('');
    fit();
    render();
    recordRecent();
  };
  el('me-open-route').onclick = () => pick('route');
  el('me-new-route').onclick = () => {
    if (replaceAllowed()) {
      routeRequest++;
      setRoute({format_version: state.format.version, waypoints: []}, '');
      status('New route created.');
    }
  };
  for (const mode of Object.keys(tools)) el('me-' + mode).onclick = () => setMode(mode);
  el('me-brush').oninput = event => {
    el('me-brush-size').textContent = event.target.value + ' px';
    draw();
  };
  el('me-cost-switch').onclick = () => {
    const visible = !costLayers.some(layerVisible);
    for (const name of costLayers) {
      state.layers[name].visible = visible;
      page.querySelector('[data-layer="' + name + '"]').checked = visible;
      if (visible && state.layers[name].opacity === 0) {
        const slider = page.querySelector('[data-opacity="' + name + '"]');
        slider.value = 100;
        slider.dispatchEvent(new Event('input'));
      }
    }
    renderCostmapSwitch();
    draw();
  };
  for (const input of page.querySelectorAll('[data-layer]')) {
    input.onchange = () => {
      state.layers[input.dataset.layer].visible = input.checked;
      if (costLayers.includes(input.dataset.layer)) renderCostmapSwitch();
      draw();
    };
  }
  function applyLayerOpacity(input) {
    const name = input.dataset.opacity;
    state.layers[name].opacity = input.valueAsNumber / 100;
    const percent = input.value + '%';
    input.setAttribute('aria-valuetext', percent);
    page.querySelector('[data-opacity-value="' + name + '"]').textContent = percent;
  }
  function saveViewPreferences() {
    const panels = Object.fromEntries(sidebarPanels.map(panel => [panel.id, panel.open]));
    const opacity = Object.fromEntries(opacityControls.map(input => [input.dataset.opacity, input.valueAsNumber]));
    try {
      localStorage.setItem(viewPreferencesKey, JSON.stringify({panels, opacity, sidebarRatio}));
    } catch (error) { /* storage is optional */ }
  }
  for (const input of opacityControls) {
    input.oninput = () => {
      applyLayerOpacity(input);
      if (costLayers.includes(input.dataset.opacity)) renderCostmapSwitch();
      saveViewPreferences();
      draw();
    };
  }

  let sidebarRatio = null;
  let columnDrag = null;

  function editorColumnBounds() {
    const style = getComputedStyle(editorLayout);
    const width = editorLayout.clientWidth;
    const available = width - columnDivider.offsetWidth;
    return {
      width, available,
      min: parseFloat(style.getPropertyValue('--me-sidebar-min')),
      max: available - parseFloat(style.getPropertyValue('--me-map-min')),
    };
  }

  function updateColumnDivider() {
    if (!columnDivider.offsetWidth) return;
    const {available, min, max} = editorColumnBounds();
    const mapShare = sidebarWidth => Math.round(100 * (available - sidebarWidth) / available);
    const percent = mapShare(editorSidebar.offsetWidth);
    columnDivider.setAttribute('aria-valuemin', String(mapShare(max)));
    columnDivider.setAttribute('aria-valuemax', String(mapShare(min)));
    columnDivider.setAttribute('aria-valuenow', String(percent));
    columnDivider.setAttribute('aria-valuetext', percent + '% map width');
  }

  function setSidebarRatio(ratio) {
    sidebarRatio = ratio;
    editorLayout.style.setProperty('--me-sidebar-size', (100 * ratio) + '%');
    updateColumnDivider();
  }

  function resizeEditorSidebar(pixels) {
    const {width, min, max} = editorColumnBounds();
    if (max < min) return;
    setSidebarRatio(Math.max(min, Math.min(max, pixels)) / width);
  }

  columnDivider.addEventListener('pointerdown', event => {
    if (event.button !== 0 || columnDrag) return;
    event.preventDefault();
    columnDivider.focus({preventScroll: true});
    columnDivider.setPointerCapture(event.pointerId);
    columnDrag = {id: event.pointerId, x: event.clientX, width: editorSidebar.getBoundingClientRect().width};
    editorLayout.classList.add('me-columns-resizing');
  });
  columnDivider.addEventListener('pointermove', event => {
    if (columnDrag?.id !== event.pointerId || !columnDivider.offsetWidth) return;
    resizeEditorSidebar(columnDrag.width + columnDrag.x - event.clientX);
  });
  columnDivider.addEventListener('lostpointercapture', event => {
    if (columnDrag?.id !== event.pointerId) return;
    columnDrag = null;
    editorLayout.classList.remove('me-columns-resizing');
    saveViewPreferences();
  });
  columnDivider.addEventListener('keydown', event => {
    const {min, max} = editorColumnBounds();
    const width = editorSidebar.offsetWidth;
    const step = event.shiftKey ? 40 : 16;
    const target = {ArrowLeft: width + step, ArrowRight: width - step, Home: max, End: min}[event.key];
    if (target === undefined) return;
    event.preventDefault();
    resizeEditorSidebar(target);
    saveViewPreferences();
  });
  new ResizeObserver(updateColumnDivider).observe(editorLayout);
  for (const [id, key] of [['me-inflation-radius', 'inflation_radius'],
    ['me-inflation-scaling', 'cost_scaling'], ['me-inflation-inscribed', 'inscribed_radius'],
    ['me-inflation-occupied', 'occupied_thresh']]) {
    el(id).onchange = () => {
      const value = Number(el(id).value);
      if (!Number.isFinite(value) || value < 0) {
        el(id).value = state.inflation[key];
        return;
      }
      state.inflation[key] = value;
      el(id).value = value;
      scheduleCostmap();
    };
  }
  el('me-cost-combine').onchange = () => {
    state.combine = el('me-cost-combine').value;
    scheduleCostmap();
  };
  el('me-cost-value').onchange = () => {
    const value = Math.max(0, Math.min(100, Math.round(Number(el('me-cost-value').value))));
    if (!Number.isFinite(value)) {
      el('me-cost-value').value = state.costPaint.value;
      return;
    }
    state.costPaint.id = null;
    state.costPaint.value = value;
    state.costPaint.color = [255, 80, 40];
    el('me-cost-value').value = value;
    el('me-cost-class-select').value = '';
    syncCostPaint();
  };
  el('me-cost-reset').onclick = () => {
    edit(() => {
      state.classCosts = Object.fromEntries(state.classLabels.map(item => [item.id, {
        global_cost: item.global_cost, local_cost: item.local_cost,
      }]));
      resetInflationSettings();
      state.combine = 'max';
      const first = state.classLabels.find(item => !reservedClasses.has(String(item.name).toLowerCase()) &&
        Math.max(item.global_cost, item.local_cost) > 0);
      state.costPaint = first
        ? {id: first.id, value: Math.max(first.global_cost, first.local_cost), color: first.rgb.slice()}
        : {id: null, value: 50, color: [255, 80, 40]};
    }, true);
    resetCostmapControls();
    costStatus('Reset cost settings.');
  };
  el('me-cost-clear').onclick = () => {
    if (!state.costStrokes.length || !confirm('Clear all manual cost edits?')) return;
    edit(() => { state.costStrokes = []; }, true);
    costStatus('Manual cost edits cleared.');
  };
  el('me-fit').onclick = fit;
  el('me-native').onclick = () => { if (state.view) zoom(1 / state.view.scale); };
  el('me-grid').onclick = event => {
    state.grid = !state.grid;
    event.currentTarget.setAttribute('aria-pressed', String(state.grid));
    draw();
  };
  el('me-zoom-in').onclick = () => stepZoom(1);
  el('me-zoom-out').onclick = () => stepZoom(-1);
  el('me-zoom-settings').onclick = event => {
    const panel = el('me-zoom-control');
    panel.hidden = !panel.hidden;
    event.currentTarget.setAttribute('aria-expanded', String(!panel.hidden));
  };
  function showZoomSensitivity() {
    const label = zoomSensitivity.value + '%';
    zoomSensitivity.setAttribute('aria-valuetext', label);
    el('me-zoom-sensitivity-value').textContent = label;
  }
  zoomSensitivity.oninput = () => {
    showZoomSensitivity();
    try {
      localStorage.setItem(zoomSensitivityKey, zoomSensitivity.value);
    } catch (error) { /* storage is optional */ }
  };
  function readAppearance(saved) {
    for (const input of appearanceControls) {
      const key = input.dataset.appearance;
      const value = saved?.[key];
      if (input.type === 'checkbox') {
        if (typeof value === 'boolean') input.checked = value;
        appearance[key] = input.checked;
      } else if (input.type === 'range') {
        if (Number.isFinite(value)) input.value = value;
        appearance[key] = input.valueAsNumber;
        const label = input.value + (input.dataset.unit || ' px');
        input.setAttribute('aria-valuetext', label);
        page.querySelector('[data-appearance-value="' + key + '"]').textContent = label;
      } else {
        if (typeof value === 'string' && /^#[0-9a-f]{6}$/i.test(value)) input.value = value;
        appearance[key] = input.value;
      }
    }
  }
  function saveAppearance() {
    try {
      localStorage.setItem(appearanceKey, JSON.stringify(appearance));
    } catch (error) { /* storage is optional */ }
    draw();
  }
  for (const input of appearanceControls) input.oninput = () => {
    readAppearance();
    saveAppearance();
  };
  el('me-appearance-reset').onclick = () => {
    readAppearance(appearanceDefaults);
    saveAppearance();
  };
  el('me-undo').onclick = () => historyStep(true);
  el('me-redo').onclick = () => historyStep(false);
  el('me-up').onclick = () => moveOrder(-1);
  el('me-down').onclick = () => moveOrder(1);
  el('me-insert').onclick = () => {
    if (!state.map || !current() || state.draft || state.drag) return;
    if (insertAfterWaypoint !== null) {
      setMode('select');
      return;
    }
    setMode('add', current().number);
    canvas.scrollIntoView({block: 'nearest'});
    canvas.focus({preventScroll: true});
  };
  el('me-select-all').onchange = event => {
    state.checkedWaypoints.clear();
    if (event.target.checked) rows().forEach(row => state.checkedWaypoints.add(row.number));
    for (const box of el('me-list').querySelectorAll('.me-waypoint-check')) {
      const waypoint = rows()[Number(box.closest('.me-waypoint-row')?.dataset.dragIndex)];
      if (waypoint) box.checked = state.checkedWaypoints.has(waypoint.number);
    }
    syncWaypointBulk();
  };
  el('me-delete-selected').onclick = removeSelectedWaypoints;
  el('me-generate-path').onclick = async () => {
    if (state.showGeneratedPath) {
      state.showGeneratedPath = false;
      render();
      draw();
      status('Generated path hidden.');
      return;
    }
    if (!state.costToken || rows().length < 2) return;
    const button = el('me-generate-path');
    button.disabled = true;
    status('Planning a cost-aware path…');
    try {
      const key = routeKey(), token = state.costToken;
      const result = await post('costmap-path', {
        token, combine: state.combine, points: rows().map(row => [row.x, row.y]),
      });
      if (token !== state.costToken || key !== routeKey()) return;
      state.generatedPath = result.path.map(([x, y]) => ({x, y}));
      state.failedEdges = result.failed_edges || [];
      state.generatedKey = key;
      state.showGeneratedPath = true;
      render();
      draw();
      status('Generated path: ' + result.planned_segments + ' of ' + result.segments +
        ' segments planned.' + (state.failedEdges.length ? ' Dashed sections are unplanned.' : ''),
        state.failedEdges.length > 0);
    } catch (error) {
      status(error.message, true);
    } finally {
      render();
    }
  };
  el('me-edit-waypoint').onclick = () => {
    if (!current() || state.draft) return;
    beginWaypointEdit('all');
    el('me-edit-controls').scrollIntoView({block: 'nearest', inline: 'nearest'});
    el('me-apply-edit').focus({preventScroll: true});
  };
  function applyWaypointEdit() {
    const draft = state.draft;
    if (!draft) return;
    state.draft = null;
    if (changed(draft, current())) edit(() => { rows()[state.selected] = draft; });
    else render();
  }
  el('me-apply-edit').onclick = () => {
    applyWaypointEdit();
    el('me-edit-waypoint').focus({preventScroll: true});
  };
  function cancelWaypointEdit() {
    state.draft = null;
    render();
    el('me-edit-waypoint').focus({preventScroll: true});
  }
  el('me-cancel-edit').onclick = cancelWaypointEdit;
  page.addEventListener('click', event => {
    if (state.selected < 0 || !(event.target instanceof Element)) return;
    if (event.target.closest('#me-canvas, #me-inspector, #me-column-divider, .me-waypoint-row, button, a, input, select, textarea, label, summary, dialog')) return;
    if (select(-1)) lastCanvasClick = null;
  });
  document.addEventListener('keydown', event => {
    if (event.defaultPrevented || event.isComposing || event.repeat || event.altKey) return;
    if (!(window.isPageVisible ? isPageVisible('map-editor') : document.body.dataset.page === 'map-editor')) return;
    if (document.querySelector('dialog[open], .modal.open, .log.open')) return;
    if (event.key === 'Escape' && state.mode === 'add') {
      event.preventDefault();
      if (state.drag?.type === 'add') {
        const pointerId = state.drag.id;
        finishDrag({pointerId}, true);
        if (canvas.hasPointerCapture(pointerId)) canvas.releasePointerCapture(pointerId);
      }
      setMode('select');
      lastCanvasClick = null;
      canvas.focus({preventScroll: true});
      return;
    }
    if (event.key === 'Escape' && state.selected >= 0 && !state.drag) {
      event.preventDefault();
      state.draft = null;
      select(-1);
      lastCanvasClick = null;
      canvas.focus({preventScroll: true});
      return;
    }
    const target = event.target;
    if (target instanceof Element && target.closest('input, textarea, select, [contenteditable="true"], [contenteditable=""]')) return;
    const modifier = event.ctrlKey || event.metaKey;
    const key = event.key.toLowerCase();
    if (modifier && key === 'z') {
      event.preventDefault();
      historyStep(!event.shiftKey);
      return;
    }
    if (modifier && (key === 'y' || (event.shiftKey && key === 'z'))) {
      event.preventDefault();
      historyStep(false);
      return;
    }
    if (modifier || !state.map || state.drag) return;
    const mode = {v: 'select', h: 'pan', p: 'pen', e: 'eraser', c: 'cost', x: 'cost-eraser',
      w: 'add', l: 'landmark'}[key];
    if (mode) {
      const button = el('me-' + mode);
      if (!button || button.disabled) return;
      event.preventDefault();
      setMode(mode);
      canvas.focus({preventScroll: true});
      return;
    }
    if (key === 'g') {
      event.preventDefault();
      el('me-grid').click();
    } else if (key === 'f') {
      event.preventDefault();
      fit();
    } else if (key === '0') {
      event.preventDefault();
      if (state.view) zoom(1 / state.view.scale);
    } else if (key === '+' || key === '=') {
      event.preventDefault();
      stepZoom(1);
    } else if (key === '-' || key === '_') {
      event.preventDefault();
      stepZoom(-1);
    }
  });
  el('me-delete').onclick = () => removeWaypoint(state.selected);
  el('me-export').onclick = () => {
    if ((!state.route && !state.map) || saving) return;
    const types = form.elements.kind;
    types.options[0].disabled = !state.route;
    types.options[1].disabled = !state.map?.editable;
    types.options[2].disabled = !state.costToken;
    types.options[3].disabled = !state.map;
    types.value = state.map?.editable && (drawingDirty() || !state.route) ? 'map' : state.route ? 'route' : 'landmarks';
    save.showModal();
    setExportName();
    form.elements.name.select();
  };
  el('me-landmarks-open').onclick = async () => {
    if (landmarksDirty() && !confirm('Replace unsaved landmarks?')) return;
    await openAssociatedLandmarks(false);
  };
  el('me-landmarks-import').onclick = () => {
    if (landmarksDirty() && !confirm('Replace unsaved landmarks?')) return;
    importFile('.json,application/json', 512 * 1024, importLandmarks);
  };
  el('me-format-import').onclick = () => importFile('.yaml,.yml', 32 * 1024, applyFormat, formatStatus);
  el('me-format-apply').onclick = () => applyFormat(el('me-format').value);
  el('me-format-export').onclick = () => {
    if (el('me-format').value !== activeFormatYaml) return formatStatus('Update the format before exporting.', true);
    download('waypoint-format.yaml', activeFormatYaml, 'application/yaml');
    formatStatus('Format exported.');
  };
  window.openMapInEditor = path => {
    setPage('map-editor');
    openMap(path);
  };
  window.addEventListener('beforeunload', event => {
    if (!(routeDirty() || draftDirty() || drawingDirty() || landmarksDirty() || state.costStrokes.length ||
        el('me-format').value !== activeFormatYaml)) return;
    event.preventDefault();
    event.returnValue = '';
  });
  try {
    const storedFormat = localStorage.getItem('sirius-waypoint-format');
    if (storedFormat) applyFormat(storedFormat, false);
  } catch (error) { /* storage is optional */ }
  try {
    const saved = localStorage.getItem(zoomSensitivityKey);
    if (saved !== null && Number.isFinite(Number(saved))) zoomSensitivity.value = saved;
  } catch (error) { /* storage is optional */ }
  showZoomSensitivity();
  let savedAppearance;
  try {
    savedAppearance = JSON.parse(localStorage.getItem(appearanceKey));
  } catch (error) { /* storage is optional */ }
  readAppearance(savedAppearance);
  let viewPreferences;
  try {
    viewPreferences = JSON.parse(localStorage.getItem(viewPreferencesKey));
  } catch (error) { /* storage is optional */ }
  if (Number.isFinite(viewPreferences?.sidebarRatio)) {
    setSidebarRatio(Math.max(0, Math.min(1, viewPreferences.sidebarRatio)));
  }
  for (const panel of sidebarPanels) {
    const open = viewPreferences?.panels?.[panel.id];
    if (typeof open === 'boolean') panel.open = open;
    panel.addEventListener('toggle', saveViewPreferences);
  }
  for (const input of opacityControls) {
    const value = viewPreferences?.opacity?.[input.dataset.opacity];
    if (Number.isFinite(value)) input.value = value;
    applyLayerOpacity(input);
  }
  setMode('select');
  render();
})();
