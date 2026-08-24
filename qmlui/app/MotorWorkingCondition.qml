/*
 * Motor dq operating-condition viewer for VESC Tool / QMLUI.
 *
 * Chart contract
 * - Question: Where is the live FOC operating point relative to configured
 *   current, voltage, MTPA and field-weakening references?
 * - Surface: Embedded VESC Tool QMLUI page.
 * - Grain: One averaged COMM_GET_VALUES sample, normally at 10-20 Hz.
 * - Encodings: id on x, iq on y; equal axis scale; measured/controller state
 *   in cyan, voltage boundary in gold, configuration/model references in grey.
 * - Truth boundary: The live point is controller telemetry. Torque, MTPA and
 *   voltage ellipse are host-side estimates calculated from mcconf.
 */

import QtQuick 2.7
import QtQuick.Controls 2.0
import QtQuick.Layouts 1.3
import QtQuick.Controls.Material 2.2

import Vedder.vesc.utility 1.0
import Vedder.vesc.commands 1.0
import Vedder.vesc.configparams 1.0

Item {
    id: mainItem
    anchors.fill: parent

    property Commands mCommands: VescIf.commands()
    property ConfigParams mMcConf: VescIf.mcConfig()

    // COMM_GET_VALUES_SELECTIVE bits 0..8, 15, 19, 20 and 21.
    readonly property int valuesMask: 0x003881ff
    readonly property int requiredValuesMask: 0x001801f0

    property bool activePolling: true
    property bool tracePaused: false
    property bool requestPending: false
    property bool dataLive: false
    property bool configReady: false
    property bool paintDirty: true
    property int sampleInterval: 50
    property int trailCapacity: 400
    property double lastSampleMs: 0
    property string interfaceMessage: "等待实时数据"

    readonly property bool compactLayout: width < 950
    readonly property color pageColor: Utility.getAppHexColor("darkBackground")
    readonly property color panelColor: Qt.lighter(pageColor, 1.14)
    readonly property color panelColor2: Qt.lighter(pageColor, 1.22)
    readonly property color textColor: Utility.getAppHexColor("lightText")
    readonly property color mutedTextColor: "#AAB5C0"
    readonly property color accentColor: "#35C6D4"
    readonly property color voltageColor: "#F2B84B"
    readonly property color referenceColor: "#AAB4BE"
    readonly property color gridColor: "#34434D"
    readonly property color faultColor: "#E57A7A"

    // mcconf snapshot. VESC stores average L and Lq-Ld.
    property double motorR: 0
    property double motorL: 0
    property double ldLqDiff: 0
    property double motorLd: 0
    property double motorLq: 0
    property double motorFlux: 0
    property int motorPoles: 0
    property double polePairs: 1
    property double currentMax: 0
    property double currentMin: 0
    property double currentMaxScale: 1
    property double currentMinScale: 1
    property double currentLimitRadius: 10
    property double inputCurrentMax: 0
    property double inputCurrentMin: 0
    property double absCurrentMax: 0
    property double maxDuty: 0.95
    property double overmodFactor: 1
    property int mtpaMode: 0
    property double fwCurrentMax: 0
    property double fwDutyStart: 0
    property double fwQFactor: 0
    property string configMessage: "尚未读取电机配置"

    // Latest telemetry.
    property double vIn: 0
    property double currentIn: 0
    property double idNow: 0
    property double iqNow: 0
    property double vdNow: 0
    property double vqNow: 0
    property double dutyNow: 0
    property double erpmNow: 0
    property double mechRpmNow: 0
    property double tempMos: 0
    property double tempMotor: 0
    property string faultText: ""

    // Host-side calculated values.
    property double currentMagnitude: 0
    property double voltageMagnitude: 0
    property double maxVoltageMagnitude: 0
    property double currentUtilization: 0
    property double voltageUtilization: 0
    property double inputCurrentUtilization: 0
    property double electricalPower: 0
    property double dcPower: 0
    property double torqueEstimate: 0
    property double mechanicalPowerEstimate: 0
    property double vdModel: 0
    property double vqModel: 0
    property double vdResidual: 0
    property double vqResidual: 0

    property string operatingState: "无数据"
    property string stateCandidate: "无数据"
    property int stateCandidateCount: 0

    // Plot state and cached geometry.
    property double axisLimit: 10
    property var trailId: []
    property var trailIq: []
    property var voltageEllipse: []
    property var mtpaPositive: []
    property var mtpaNegative: []
    property double ellipseErpm: 1e30
    property double ellipseVin: 1e30

    function finiteNumber(value) {
        return typeof value === "number" && isFinite(value) && !isNaN(value)
    }

    function safeNumber(value, fallback) {
        return finiteNumber(value) ? value : fallback
    }

    function magnitude(a, b) {
        return Math.sqrt(a * a + b * b)
    }

    function formatNumber(value, decimals) {
        if (!finiteNumber(value)) {
            return "--"
        }
        return Number(value).toFixed(decimals)
    }

    function formatPercent(value) {
        if (!finiteNumber(value)) {
            return "--"
        }
        return Number(value * 100).toFixed(0) + "%"
    }

    function hasParam(name) {
        return mMcConf && mMcConf.hasParam(name)
    }

    function confDouble(name, fallback) {
        return hasParam(name) ? safeNumber(mMcConf.getParamDouble(name), fallback) : fallback
    }

    function confInt(name, fallback) {
        return hasParam(name) ? mMcConf.getParamInt(name) : fallback
    }

    function confEnum(name, fallback) {
        return hasParam(name) ? mMcConf.getParamEnum(name) : fallback
    }

    function refreshConfig() {
        motorR = confDouble("foc_motor_r", 0)
        motorL = confDouble("foc_motor_l", 0)
        ldLqDiff = confDouble("foc_motor_ld_lq_diff", 0)
        motorLd = motorL - ldLqDiff * 0.5
        motorLq = motorL + ldLqDiff * 0.5
        motorFlux = confDouble("foc_motor_flux_linkage", 0)
        motorPoles = confInt("si_motor_poles", 0)
        polePairs = motorPoles >= 2 ? motorPoles / 2.0 : 1

        currentMax = confDouble("l_current_max", 0)
        currentMin = confDouble("l_current_min", 0)
        currentMaxScale = confDouble("l_current_max_scale", 1)
        currentMinScale = confDouble("l_current_min_scale", 1)
        inputCurrentMax = confDouble("l_in_current_max", 0)
        inputCurrentMin = confDouble("l_in_current_min", 0)
        absCurrentMax = confDouble("l_abs_current_max", 0)
        maxDuty = confDouble("l_max_duty", 0.95)
        overmodFactor = confDouble("foc_overmod_factor", 1)
        mtpaMode = confEnum("foc_mtpa_mode", 0)
        fwCurrentMax = confDouble("foc_fw_current_max", 0)
        fwDutyStart = confDouble("foc_fw_duty_start", 0)
        fwQFactor = confDouble("foc_fw_q_current_factor", 0)

        var posLimit = Math.abs(currentMax * currentMaxScale)
        var negLimit = Math.abs(currentMin * currentMinScale)
        currentLimitRadius = Math.max(posLimit, negLimit, 1)

        configReady = motorR > 0 && motorLd > 0 && motorLq > 0 &&
                motorFlux > 0 && motorPoles >= 2 && maxDuty > 0

        if (configReady) {
            configMessage = "mcconf模型有效"
        } else {
            configMessage = "mcconf参数不完整，模型曲线暂不可用"
        }

        axisLimit = Math.max(10, currentLimitRadius * 1.18)
        buildMtpaCurve()
        rebuildVoltageEllipse(true)
        paintDirty = true
    }

    function buildMtpaCurve() {
        var positive = []
        var negative = []

        if (!configReady || mtpaMode === 0 || Math.abs(ldLqDiff) < 1e-12) {
            mtpaPositive = positive
            mtpaNegative = negative
            return
        }

        var count = 90
        for (var index = 0; index <= count; index++) {
            var current = currentLimitRadius * index / count
            var root = Math.sqrt(motorFlux * motorFlux +
                                 8.0 * Math.pow(ldLqDiff * current, 2))
            var idM = (motorFlux - root) / (4.0 * ldLqDiff)
            var iqSquared = Math.max(0, current * current - idM * idM)
            var iqM = Math.sqrt(iqSquared)
            positive.push({"x": idM, "y": iqM})
            negative.push({"x": idM, "y": -iqM})
        }

        mtpaPositive = positive
        mtpaNegative = negative
    }

    function rebuildVoltageEllipse(force) {
        if (!configReady || vIn <= 0) {
            voltageEllipse = []
            return
        }

        if (!force && Math.abs(erpmNow - ellipseErpm) < 100 &&
                Math.abs(vIn - ellipseVin) < 0.20) {
            return
        }

        ellipseErpm = erpmNow
        ellipseVin = vIn

        var omegaE = erpmNow * 2.0 * Math.PI / 60.0
        var uMax = vIn / Math.sqrt(3.0) * maxDuty * overmodFactor
        var determinant = motorR * motorR + omegaE * omegaE * motorLd * motorLq
        var points = []

        if (determinant < 1e-14 || uMax <= 0) {
            voltageEllipse = points
            return
        }

        var count = 180
        for (var index = 0; index <= count; index++) {
            var angle = 2.0 * Math.PI * index / count
            var ud = uMax * Math.cos(angle)
            var uqMinusBemf = uMax * Math.sin(angle) - omegaE * motorFlux
            var idE = (motorR * ud + omegaE * motorLq * uqMinusBemf) / determinant
            var iqE = (-omegaE * motorLd * ud + motorR * uqMinusBemf) / determinant
            points.push({"x": idE, "y": iqE})
        }

        voltageEllipse = points
    }

    function updateAxisLimit() {
        var wanted = Math.max(10, currentLimitRadius * 1.18,
                              Math.abs(idNow) * 1.25,
                              Math.abs(iqNow) * 1.25)
        if (wanted > axisLimit) {
            axisLimit = wanted
        }
    }

    function faultIsActive() {
        var value = faultText ? faultText.toLowerCase() : ""
        return value.length > 0 && value !== "none" &&
                value.indexOf("fault_code_none") < 0 &&
                value.indexOf("no fault") < 0
    }

    function calculateCandidateState() {
        if (!dataLive) {
            return "无数据"
        }
        if (faultIsActive()) {
            return "故障"
        }
        if (Math.abs(erpmNow) < 60 && currentMagnitude < 1.0) {
            return "待机"
        }
        if (fwCurrentMax > 0 && idNow < -Math.max(1.0, fwCurrentMax * 0.08) &&
                (Math.abs(dutyNow) > fwDutyStart || voltageUtilization > 0.90)) {
            return "弱磁"
        }
        if (voltageUtilization >= 0.96 || Math.abs(dutyNow) >= maxDuty * 0.985) {
            return "电压受限"
        }
        if (currentUtilization >= 0.96) {
            return "电流受限"
        }
        if (dcPower < -20) {
            return "回馈"
        }
        return "运行"
    }

    function updateOperatingState(immediate) {
        var candidate = calculateCandidateState()
        if (immediate || candidate === "故障" || candidate === "无数据") {
            operatingState = candidate
            stateCandidate = candidate
            stateCandidateCount = 0
            return
        }

        if (candidate === stateCandidate) {
            stateCandidateCount++
        } else {
            stateCandidate = candidate
            stateCandidateCount = 1
        }

        if (stateCandidateCount >= 3) {
            operatingState = stateCandidate
        }
    }

    function appendTrail(idValue, iqValue) {
        if (tracePaused) {
            return
        }

        trailId.push(idValue)
        trailIq.push(iqValue)
        if (trailId.length > trailCapacity) {
            var removeCount = trailId.length - trailCapacity
            trailId.splice(0, removeCount)
            trailIq.splice(0, removeCount)
        }
    }

    function clearTrail() {
        trailId = []
        trailIq = []
        paintDirty = true
    }

    function processValues(values, mask) {
        requestPending = false
        requestTimeout.stop()

        // Ignore responses that do not contain the dq fields required by this page.
        if (mask !== undefined && mask !== 0 &&
                ((mask & requiredValuesMask) !== requiredValuesMask)) {
            return
        }

        vIn = safeNumber(values.v_in, 0)
        currentIn = safeNumber(values.current_in, 0)
        idNow = safeNumber(values.id, 0)
        iqNow = safeNumber(values.iq, 0)
        vdNow = safeNumber(values.vd, 0)
        vqNow = safeNumber(values.vq, 0)
        dutyNow = safeNumber(values.duty_now, 0)
        erpmNow = safeNumber(values.rpm, 0)
        mechRpmNow = erpmNow / Math.max(polePairs, 1)
        tempMos = safeNumber(values.temp_mos, 0)
        tempMotor = safeNumber(values.temp_motor, 0)
        faultText = values.fault_str ? values.fault_str : ""

        currentMagnitude = magnitude(idNow, iqNow)
        voltageMagnitude = magnitude(vdNow, vqNow)
        maxVoltageMagnitude = vIn > 0 ?
                    vIn / Math.sqrt(3.0) * maxDuty * overmodFactor : 0

        var directionalLimit = iqNow >= 0 ?
                    Math.abs(currentMax * currentMaxScale) :
                    Math.abs(currentMin * currentMinScale)
        if (directionalLimit < 1e-6) {
            directionalLimit = currentLimitRadius
        }
        currentUtilization = currentMagnitude / Math.max(directionalLimit, 1e-6)
        voltageUtilization = voltageMagnitude / Math.max(maxVoltageMagnitude, 1e-6)

        var inputLimit = currentIn >= 0 ? Math.abs(inputCurrentMax) : Math.abs(inputCurrentMin)
        inputCurrentUtilization = inputLimit > 1e-6 ? Math.abs(currentIn) / inputLimit : 0

        electricalPower = 1.5 * (vdNow * idNow + vqNow * iqNow)
        dcPower = vIn * currentIn

        var omegaE = erpmNow * 2.0 * Math.PI / 60.0
        var omegaM = omegaE / Math.max(polePairs, 1)
        torqueEstimate = configReady ? 1.5 * polePairs *
                (motorFlux * iqNow + (motorLd - motorLq) * idNow * iqNow) : 0
        mechanicalPowerEstimate = torqueEstimate * omegaM

        vdModel = configReady ? motorR * idNow - omegaE * motorLq * iqNow : 0
        vqModel = configReady ? motorR * iqNow +
                omegaE * (motorLd * idNow + motorFlux) : 0
        vdResidual = vdNow - vdModel
        vqResidual = vqNow - vqModel

        lastSampleMs = Date.now()
        dataLive = true
        interfaceMessage = "实时数据正常"
        appendTrail(idNow, iqNow)
        updateAxisLimit()
        rebuildVoltageEllipse(false)
        updateOperatingState(false)
        paintDirty = true
    }

    function stateColor() {
        if (operatingState === "故障") {
            return faultColor
        }
        if (operatingState === "电压受限" || operatingState === "弱磁") {
            return voltageColor
        }
        if (!dataLive) {
            return mutedTextColor
        }
        return accentColor
    }

    function kpiTitle(index) {
        switch (index) {
        case 0: return "工况"
        case 1: return "转速"
        case 2: return "dq电流"
        case 3: return "dq电压"
        case 4: return "矢量利用率"
        default: return "功率"
        }
    }

    function kpiValue(index) {
        switch (index) {
        case 0: return operatingState
        case 1: return formatNumber(mechRpmNow, 0) + " rpm"
        case 2: return formatNumber(idNow, 1) + " / " + formatNumber(iqNow, 1) + " A"
        case 3: return formatNumber(vdNow, 1) + " / " + formatNumber(vqNow, 1) + " V"
        case 4: return formatPercent(currentUtilization) + " / " + formatPercent(voltageUtilization)
        default: return formatNumber(dcPower, 0) + " W"
        }
    }

    function kpiSubtitle(index) {
        switch (index) {
        case 0: return dataLive ? faultText : interfaceMessage
        case 1: return formatNumber(erpmNow, 0) + " ERPM"
        case 2: return "id / iq，|I|=" + formatNumber(currentMagnitude, 1) + " A"
        case 3: return "vd / vq，|U|=" + formatNumber(voltageMagnitude, 1) + " V"
        case 4: return "电流 / 电压"
        default: return "DC；dq=" + formatNumber(electricalPower, 0) + " W"
        }
    }

    Component.onCompleted: {
        refreshConfig()
        mCommands.getMcconf()
    }

    Rectangle {
        anchors.fill: parent
        color: pageColor
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8
        spacing: 8

        RowLayout {
            Layout.fillWidth: true
            spacing: 8

            ColumnLayout {
                Layout.fillWidth: true
                spacing: 0

                Text {
                    text: "电机 dq 工况"
                    color: textColor
                    font.pixelSize: 20
                    font.bold: true
                }

                Text {
                    text: "实线点/轨迹为控制器遥测；边界与转矩为上位机模型估算"
                    color: mutedTextColor
                    font.pixelSize: 11
                    elide: Text.ElideRight
                    Layout.fillWidth: true
                }
            }

            Switch {
                id: pollingSwitch
                text: "主动轮询"
                checked: activePolling
                onToggled: activePolling = checked
            }

            Button {
                text: tracePaused ? "继续轨迹" : "暂停轨迹"
                onClicked: tracePaused = !tracePaused
            }

            Button {
                text: "清除"
                onClicked: clearTrail()
            }

            Button {
                text: "刷新配置"
                onClicked: mCommands.getMcconf()
            }
        }

        GridLayout {
            Layout.fillWidth: true
            columns: compactLayout ? 2 : 6
            columnSpacing: 7
            rowSpacing: 7

            Repeater {
                model: 6

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: compactLayout ? 64 : 72
                    radius: 5
                    color: panelColor
                    border.width: index === 0 ? 2 : 1
                    border.color: index === 0 ? stateColor() : gridColor

                    Column {
                        anchors.fill: parent
                        anchors.margins: 8
                        spacing: 2

                        Text {
                            width: parent.width
                            text: kpiTitle(index)
                            color: mutedTextColor
                            font.pixelSize: 11
                            elide: Text.ElideRight
                        }

                        Text {
                            width: parent.width
                            text: kpiValue(index)
                            color: index === 0 ? stateColor() : textColor
                            font.pixelSize: compactLayout ? 15 : 17
                            font.bold: true
                            font.family: "DejaVu Sans Mono"
                            elide: Text.ElideRight
                        }

                        Text {
                            width: parent.width
                            text: kpiSubtitle(index)
                            color: mutedTextColor
                            font.pixelSize: 10
                            elide: Text.ElideRight
                        }
                    }
                }
            }
        }

        GridLayout {
            id: contentGrid
            Layout.fillWidth: true
            Layout.fillHeight: true
            columns: compactLayout ? 1 : 2
            columnSpacing: 8
            rowSpacing: 8

            Rectangle {
                id: chartCard
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.preferredWidth: compactLayout ? 800 : 680
                Layout.preferredHeight: compactLayout ? 420 : 520
                Layout.minimumHeight: compactLayout ? 280 : 360
                radius: 5
                color: panelColor
                border.color: gridColor

                Item {
                    id: chartHeader
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.top: parent.top
                    height: 46

                    Text {
                        anchors.left: parent.left
                        anchors.leftMargin: 12
                        anchors.verticalCenter: parent.verticalCenter
                        text: "id–iq 工作平面"
                        color: textColor
                        font.pixelSize: 15
                        font.bold: true
                    }

                    Row {
                        anchors.right: parent.right
                        anchors.rightMargin: 10
                        anchors.verticalCenter: parent.verticalCenter
                        spacing: 10

                        Text { text: "● 实时"; color: accentColor; font.pixelSize: 10 }
                        Text { text: "━ 电流限制"; color: referenceColor; font.pixelSize: 10 }
                        Text { text: "━ 电压椭圆"; color: voltageColor; font.pixelSize: 10 }
                        Text { text: "┄ MTPA"; color: referenceColor; font.pixelSize: 10 }
                    }
                }

                Canvas {
                    id: dqCanvas
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.top: chartHeader.bottom
                    anchors.bottom: parent.bottom
                    renderTarget: Canvas.Image

                    function niceStep(rawStep) {
                        if (rawStep <= 0 || !isFinite(rawStep)) {
                            return 1
                        }
                        var exponent = Math.floor(Math.log(rawStep) / Math.LN10)
                        var fraction = rawStep / Math.pow(10, exponent)
                        var niceFraction = fraction <= 1 ? 1 :
                                (fraction <= 2 ? 2 : (fraction <= 5 ? 5 : 10))
                        return niceFraction * Math.pow(10, exponent)
                    }

                    function setDash(ctx, dash) {
                        if (ctx.setLineDash) {
                            ctx.setLineDash(dash)
                        }
                    }

                    function drawSeries(ctx, points, mapX, mapY, color, width, dash) {
                        if (!points || points.length < 2) {
                            return
                        }
                        ctx.save()
                        ctx.strokeStyle = color
                        ctx.lineWidth = width
                        setDash(ctx, dash)
                        ctx.beginPath()
                        ctx.moveTo(mapX(points[0].x), mapY(points[0].y))
                        for (var index = 1; index < points.length; index++) {
                            ctx.lineTo(mapX(points[index].x), mapY(points[index].y))
                        }
                        ctx.stroke()
                        ctx.restore()
                    }

                    onPaint: {
                        var ctx = getContext("2d")
                        ctx.reset()
                        ctx.clearRect(0, 0, width, height)

                        var leftMargin = 58
                        var rightMargin = 24
                        var topMargin = 16
                        var bottomMargin = 48
                        var availableWidth = Math.max(20, width - leftMargin - rightMargin)
                        var availableHeight = Math.max(20, height - topMargin - bottomMargin)
                        var plotSize = Math.min(availableWidth, availableHeight)
                        var plotLeft = leftMargin + (availableWidth - plotSize) / 2
                        var plotTop = topMargin + (availableHeight - plotSize) / 2
                        var plotRight = plotLeft + plotSize
                        var plotBottom = plotTop + plotSize
                        var limit = Math.max(axisLimit, 1)

                        function mapX(value) {
                            return plotLeft + (value + limit) * plotSize / (2 * limit)
                        }
                        function mapY(value) {
                            return plotTop + (limit - value) * plotSize / (2 * limit)
                        }

                        ctx.fillStyle = Qt.lighter(pageColor, 1.05)
                        ctx.fillRect(plotLeft, plotTop, plotSize, plotSize)

                        var step = niceStep((2 * limit) / 8)
                        var firstTick = Math.ceil(-limit / step) * step
                        ctx.font = "10px DejaVu Sans Mono"
                        ctx.textBaseline = "middle"
                        ctx.lineWidth = 1

                        for (var tick = firstTick; tick <= limit + step * 0.2; tick += step) {
                            var xPixel = mapX(tick)
                            var yPixel = mapY(tick)
                            var isZero = Math.abs(tick) < step * 0.01
                            ctx.strokeStyle = isZero ? "#71808A" : gridColor
                            ctx.beginPath()
                            ctx.moveTo(xPixel, plotTop)
                            ctx.lineTo(xPixel, plotBottom)
                            ctx.moveTo(plotLeft, yPixel)
                            ctx.lineTo(plotRight, yPixel)
                            ctx.stroke()

                            ctx.fillStyle = mutedTextColor
                            ctx.textAlign = "center"
                            ctx.fillText(formatNumber(tick, step < 1 ? 1 : 0), xPixel, plotBottom + 16)
                            ctx.textAlign = "right"
                            ctx.fillText(formatNumber(tick, step < 1 ? 1 : 0), plotLeft - 8, yPixel)
                        }

                        ctx.strokeStyle = "#60717D"
                        ctx.strokeRect(plotLeft, plotTop, plotSize, plotSize)

                        // Keep large low-speed voltage ellipses inside the plot area.
                        ctx.save()
                        ctx.beginPath()
                        ctx.rect(plotLeft, plotTop, plotSize, plotSize)
                        ctx.clip()

                        // Configured motor current vector circle.
                        var currentRadiusPx = currentLimitRadius * plotSize / (2 * limit)
                        ctx.save()
                        ctx.strokeStyle = referenceColor
                        ctx.lineWidth = 1.5
                        setDash(ctx, [])
                        ctx.beginPath()
                        ctx.arc(mapX(0), mapY(0), currentRadiusPx, 0, 2 * Math.PI)
                        ctx.stroke()
                        ctx.restore()

                        // Model/configuration references.
                        drawSeries(ctx, voltageEllipse, mapX, mapY, voltageColor, 2.0, [])
                        drawSeries(ctx, mtpaPositive, mapX, mapY, referenceColor, 1.5, [6, 4])
                        drawSeries(ctx, mtpaNegative, mapX, mapY, referenceColor, 1.5, [6, 4])

                        // Field weakening value is additional negative d current, not a total-id limit.
                        if (fwCurrentMax > 0 && fwCurrentMax < limit * 1.5) {
                            ctx.save()
                            ctx.strokeStyle = "#74828C"
                            ctx.lineWidth = 1
                            setDash(ctx, [2, 4])
                            ctx.beginPath()
                            ctx.moveTo(mapX(-fwCurrentMax), plotTop)
                            ctx.lineTo(mapX(-fwCurrentMax), plotBottom)
                            ctx.stroke()
                            ctx.fillStyle = mutedTextColor
                            ctx.textAlign = "left"
                            ctx.textBaseline = "top"
                            ctx.font = "9px sans-serif"
                            ctx.fillText("FW追加量", mapX(-fwCurrentMax) + 3, plotTop + 3)
                            ctx.restore()
                        }

                        // Recent telemetry trail, grouped to keep Canvas work bounded.
                        if (trailId.length > 1) {
                            ctx.save()
                            ctx.strokeStyle = accentColor
                            ctx.globalAlpha = 0.55
                            ctx.lineWidth = 1.5
                            setDash(ctx, [])
                            ctx.beginPath()
                            ctx.moveTo(mapX(trailId[0]), mapY(trailIq[0]))
                            for (var trailIndex = 1; trailIndex < trailId.length; trailIndex++) {
                                ctx.lineTo(mapX(trailId[trailIndex]), mapY(trailIq[trailIndex]))
                            }
                            ctx.stroke()
                            ctx.restore()
                        }

                        if (dataLive) {
                            var pointX = mapX(idNow)
                            var pointY = mapY(iqNow)
                            ctx.save()
                            ctx.fillStyle = accentColor
                            ctx.strokeStyle = "#EAFDFF"
                            ctx.lineWidth = 2
                            ctx.beginPath()
                            ctx.arc(pointX, pointY, 6, 0, 2 * Math.PI)
                            ctx.fill()
                            ctx.stroke()
                            ctx.restore()
                        }

                        ctx.restore()

                        ctx.fillStyle = textColor
                        ctx.font = "12px sans-serif"
                        ctx.textAlign = "center"
                        ctx.textBaseline = "bottom"
                        ctx.fillText("d轴电流 id (A)", (plotLeft + plotRight) / 2, height - 4)

                        ctx.save()
                        ctx.translate(14, (plotTop + plotBottom) / 2)
                        ctx.rotate(-Math.PI / 2)
                        ctx.textAlign = "center"
                        ctx.textBaseline = "top"
                        ctx.fillText("q轴电流 iq (A)", 0, 0)
                        ctx.restore()
                    }
                }
            }

            Rectangle {
                id: detailCard
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.preferredWidth: compactLayout ? 800 : 330
                Layout.preferredHeight: compactLayout ? 260 : 520
                Layout.minimumHeight: compactLayout ? 190 : 360
                radius: 5
                color: panelColor
                border.color: gridColor

                Text {
                    id: detailTitle
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.top: parent.top
                    anchors.margins: 12
                    text: "模型与诊断"
                    color: textColor
                    font.pixelSize: 15
                    font.bold: true
                }

                Flickable {
                    id: detailScroll
                    anchors.left: parent.left
                    anchors.right: parent.right
                    anchors.top: detailTitle.bottom
                    anchors.bottom: parent.bottom
                    anchors.margins: 10
                    clip: true
                    contentWidth: width
                    contentHeight: detailColumn.implicitHeight
                    flickableDirection: Flickable.VerticalFlick
                    boundsBehavior: Flickable.StopAtBounds

                    Column {
                        id: detailColumn
                        width: Math.max(100, detailScroll.width - 8)
                        spacing: 10

                        Text {
                            width: parent.width
                            text: "配置快照"
                            color: accentColor
                            font.bold: true
                            font.pixelSize: 12
                        }

                        Text {
                            width: parent.width
                            color: textColor
                            font.family: "DejaVu Sans Mono"
                            font.pixelSize: 11
                            wrapMode: Text.Wrap
                            text:
                                "R   " + formatNumber(motorR * 1000, 3) + " mΩ\n" +
                                "Ld  " + formatNumber(motorLd * 1000000, 2) + " µH\n" +
                                "Lq  " + formatNumber(motorLq * 1000000, 2) + " µH\n" +
                                "ψf  " + formatNumber(motorFlux * 1000, 3) + " mWb\n" +
                                "极数 " + motorPoles + "，极对数 " + formatNumber(polePairs, 1)
                        }

                        Rectangle { width: parent.width; height: 1; color: gridColor }

                        Text {
                            width: parent.width
                            text: "上位机计算"
                            color: accentColor
                            font.bold: true
                            font.pixelSize: 12
                        }

                        Text {
                            width: parent.width
                            color: textColor
                            font.family: "DejaVu Sans Mono"
                            font.pixelSize: 11
                            wrapMode: Text.Wrap
                            text:
                                "转矩估算  " + formatNumber(torqueEstimate, 2) + " N·m\n" +
                                "机械功率  " + formatNumber(mechanicalPowerEstimate, 0) + " W\n" +
                                "dq功率    " + formatNumber(electricalPower, 0) + " W\n" +
                                "DC功率    " + formatNumber(dcPower, 0) + " W\n" +
                                "Umax      " + formatNumber(maxVoltageMagnitude, 2) + " V"
                        }

                        Rectangle { width: parent.width; height: 1; color: gridColor }

                        Text {
                            width: parent.width
                            text: "模型残差"
                            color: accentColor
                            font.bold: true
                            font.pixelSize: 12
                        }

                        Text {
                            width: parent.width
                            color: textColor
                            font.family: "DejaVu Sans Mono"
                            font.pixelSize: 11
                            wrapMode: Text.Wrap
                            text:
                                "vd模型/实际 " + formatNumber(vdModel, 2) + " / " + formatNumber(vdNow, 2) + " V\n" +
                                "vq模型/实际 " + formatNumber(vqModel, 2) + " / " + formatNumber(vqNow, 2) + " V\n" +
                                "Δvd / Δvq   " + formatNumber(vdResidual, 2) + " / " + formatNumber(vqResidual, 2) + " V"
                        }

                        Rectangle { width: parent.width; height: 1; color: gridColor }

                        Text {
                            width: parent.width
                            text: "限制与通信"
                            color: accentColor
                            font.bold: true
                            font.pixelSize: 12
                        }

                        Text {
                            width: parent.width
                            color: mutedTextColor
                            font.pixelSize: 11
                            wrapMode: Text.Wrap
                            text:
                                "电机电流 " + formatNumber(currentMin * currentMinScale, 1) +
                                " … " + formatNumber(currentMax * currentMaxScale, 1) + " A\n" +
                                "输入电流 " + formatNumber(inputCurrentMin, 1) +
                                " … " + formatNumber(inputCurrentMax, 1) + " A\n" +
                                "Duty/过调制 " + formatNumber(maxDuty, 3) +
                                " / " + formatNumber(overmodFactor, 3) + "\n" +
                                "MTPA模式 " + mtpaMode + "，弱磁上限 " +
                                formatNumber(fwCurrentMax, 1) + " A\n" +
                                configMessage + "；" + interfaceMessage
                        }

                        Text {
                            width: parent.width
                            color: voltageColor
                            font.pixelSize: 10
                            wrapMode: Text.Wrap
                            text: "提示：vd/vq与id/iq是查询间隔平均值；模型未补偿磁饱和、温升及逆变器损耗。"
                        }
                    }
                }
            }
        }
    }

    Connections {
        target: mMcConf

        function onUpdated() {
            refreshConfig()
        }
    }

    Connections {
        target: mCommands

        function onValuesReceived(values, mask) {
            processValues(values, mask)
        }
    }

    Timer {
        id: pollTimer
        interval: sampleInterval
        repeat: true
        running: mainItem.visible && activePolling

        onTriggered: {
            if (!requestPending) {
                requestPending = true
                try {
                    mCommands.getValuesSelective(valuesMask)
                    requestTimeout.restart()
                } catch (error) {
                    requestPending = false
                    activePolling = false
                    interfaceMessage = "当前VESC Tool不支持选择性实时数据"
                }
            }
        }
    }

    Timer {
        id: requestTimeout
        interval: Math.max(500, sampleInterval * 8)
        repeat: false

        onTriggered: {
            requestPending = false
            interfaceMessage = "实时数据请求超时"
        }
    }

    Timer {
        interval: 200
        repeat: true
        running: mainItem.visible

        onTriggered: {
            if (dataLive && Date.now() - lastSampleMs > 1000) {
                dataLive = false
                interfaceMessage = "实时数据已过期"
                updateOperatingState(true)
                paintDirty = true
            }
        }
    }

    Timer {
        interval: 50
        repeat: true
        running: mainItem.visible

        onTriggered: {
            if (paintDirty) {
                paintDirty = false
                dqCanvas.requestPaint()
            }
        }
    }
}
