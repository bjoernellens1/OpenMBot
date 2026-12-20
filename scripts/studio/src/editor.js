// Adapted from ViperIDE src/editor.js at 6bbfb5036248312b8b2b4e7d81735acedaa8c9b6.
// SPDX-FileCopyrightText: 2024 Volodymyr Shymanskyy
// SPDX-License-Identifier: MIT
// See ../VIPERIDE-LICENSE. Python-only subset; device-specific lint omitted.
import { basicSetup, EditorView } from 'codemirror';
import { EditorState } from '@codemirror/state';
import { indentUnit } from '@codemirror/language';
import { keymap } from '@codemirror/view';
import { indentWithTab } from '@codemirror/commands';
import { python } from '@codemirror/lang-python';
import { monokaiInit } from '@uiw/codemirror-theme-monokai';
import { highlightSelectionMatches } from '@codemirror/search';

export function createNewEditor(editorElement, content, onChange) {
    return new EditorView({
        parent: editorElement,
        state: EditorState.create({
            doc: content,
            extensions: [
                basicSetup,
                highlightSelectionMatches({ minSelectionLength: 2 }),
                monokaiInit({
                    settings: {
                        fontFamily: '"Hack", "Droid Sans Mono", monospace',
                        background: 'var(--bg-color-edit)',
                        gutterBackground: 'var(--bg-color-edit)',
                    },
                }),
                keymap.of([indentWithTab]),
                indentUnit.of('    '), python(),
                EditorView.lineWrapping,
                EditorView.updateListener.of(update => {
                    if (update.docChanged) onChange(update.state.doc.toString());
                }),
            ],
        }),
    });
}
