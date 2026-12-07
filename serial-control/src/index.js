import UI from '@alexgyver/ui';
import SerialJS from '@alexgyver/serial';
import './index.css';

let serial = new SerialJS({ baud: 9600 });

document.addEventListener('DOMContentLoaded', () => {
    // connect
    let ui_1 = new UI({ title: 'GhexSerialControl', parent: cont1 })
        .addButton('select', 'Select', () => serial.select())
        .addButtons({
            connect: ['Connect', () => serial.open()],
            disconnect: ['Disconnect', () => serial.close()]
        })
        .addLabel('name', 'Name', 'none')
        .addLabel('state', 'State', 'closed', 'red');

    serial.onchange = state => {
        ui_1.state = state;
        ui_1.widget('state').color = state == 'open' ? 'green' : 'red';
        if (state == 'open') serial.sendText('update:\n');
    }
    serial.onselect = name => ui_1.name = name;

    // info
    ui_1.addSpace();

    for (let i = 0; i < 6; i++) {
        ui_1.addProgress('pwm' + i, 'PWM ' + i, 0, -511, 511);
    }
    ui_1.addSpace();

    for (let i = 0; i < 6; i++) {
        ui_1.addLabel('enc' + i, 'Encoder ' + i, '0');
    }

    ui_1.addSpace();
    ui_1.addLabel('halls', 'Halls', '0');
    ui_1.addLabel('vbat', 'VBat', '0');

    // control
    let ui_2 = new UI({ parent: cont2 });
    ui_2.setAccordion(true);

    ui_2.beginGroup('walk_mode', 'Walk mode')
        .addJoy('drive', 'Drive', 0)
        // .addButtons({ stand: ['Встать'], lie: ['Лечь'] })
        .addSlider('periodMs', 'Период, мс', 1000, 500, 1000, 100)
        .addSlider('duty', 'Медленная фаза, %', 60, 45, 80, 1)
        .addSlider('sweep', 'Угол опорной фазы, °', 60, 30, 150, 5)
        .addSlider('blend', 'Сглаживание фаз, °', 0, 0, 90, 5)
        .addSlider('standby', 'Опорный / парковочный угол, °', 0, -90, 90, 5)
        .addSlider('turnDuty', 'Асимметрия опоры, %', 6, 0, 12, 1)
        .addSlider('turnOffset', 'Смещение при повороте, °', 8, 0, 30, 1)
    ui_2.endGroup();

    ui_2.beginGroup('duty_mode', 'Duty mode');
    for (let i = 0; i < 6; i++) {
        ui_2.addSlider('raw' + i, 'Motor ' + i, 0, -515, 515, 5);
    }
    ui_2.endGroup();

    ui_2.beginGroup('manual_mode', 'Manual mode')

    const minmax = 2464 / 2;
    for (let i = 0; i < 6; i++) {
        ui_2.addSlider('pos' + i, 'Pos ' + i, 0, -minmax, minmax, 5);
    }
    ui_2.addSpace();
    ui_2.addSlider('poses', 'Poses ', 0, -minmax, minmax, 5);
    ui_2.endGroup();

    ui_2.addSpace();
    ui_2.addSlider('P', 'P', 0, 0, 5, 0.1)
        .addSlider('I', 'I', 0, 0, 5, 0.05)
        .addSlider('D', 'D', 0, 0, 1, 0.01)

    ui_2.addSpace()
        .addButton('disable', 'Disable')
        .addButton('calibrate', 'Calibrate ground')
        .addButton('calibrateH', 'Calibrate hall')
        .addButton('reset', 'Reset enc')
        .addButton('update', 'Update cfg');

    //
    [ui_1, ui_2].forEach(ui => ui.onChange((id, v) => {
        if (typeof v == "boolean") v = +v;
        if (id == 'drive') {
            serial.sendText('driveX:' + Math.round(v[0] * 127) + '\n');
            serial.sendText('driveY:' + Math.round(v[1] * 127) + '\n');
            return;
        }
        serial.sendText(id + ':' + v + '\n');
    }));

    serial.ontext = t => {
        let [k, v] = t.split(':');
        ui_1.set(k, v);
        ui_2.set(k, v);
    }
});